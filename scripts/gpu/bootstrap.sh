#!/usr/bin/env bash
# Run one GPU job end to end on a fresh Nvidia Brev instance, unattended:
#   host checks -> clone repo -> validate job -> pull Isaac Sim container -> run the job headless
#   -> encode MP4 -> commit results to a new branch and push.
# Every network or GPU step has a timeout; nothing prompts. Results are pushed even when tasks fail.
# If the push fails, the results are left as a tarball and the script says so: do not delete the
# instance until they are copied off.
#
# Usage (on the Brev instance; runbook: jobs/README.md):
#   bash bootstrap.sh --repo <git URL> --job jobs/session_01.yaml --accept-eula [options]
#
# Options:
#   --repo URL        repository to clone (needs read access; push access for results)
#   --ref NAME        branch or tag to run (default: main)
#   --job PATH        job file, relative to the repo root
#   --accept-eula     required: you accept the NVIDIA Isaac Sim EULA (passed to the container as ACCEPT_EULA=Y)
#   --tag TAG         override the container tag from the job file
#   --workdir DIR     working directory (default: ~/isaac_job)
#   --push-branch B   branch for the results commit (default: results/<session>-<run id>)
#   --no-push         keep results local (tarball in the workdir)
#   --check-only      stop after host checks, clone and job validation (no pull, no GPU run)
#   --detach          re-run this script in the background (survives SSH disconnect); prints the log path
#
# Environment (optional):
#   NGC_API_KEY                        docker login to nvcr.io before pulling, if the image needs it
#   GIT_AUTHOR_NAME / GIT_AUTHOR_EMAIL identity for the results commit (default: a generic job identity)
#
# Exit codes: 0 all tasks passed; 1 some task failed; 2 Isaac Sim startup failed; 3 runner watchdog
# timeout; 10 bad arguments or host check; 11 clone; 12 invalid job; 13 image pull; 124 container run
# timed out; 20 results not pushed (tarball kept).

set -Eeuo pipefail

ARGS=("$@")
REPO_URL="" REF="main" JOB="" EULA=0 TAG_OVERRIDE="" WORKDIR="$HOME/isaac_job" PUSH_BRANCH=""
NO_PUSH=0 CHECK_ONLY=0 DETACH=0

usage() { sed -n '2,30p' "$0" | sed 's/^# \{0,1\}//'; }
while [ $# -gt 0 ]; do
  case "$1" in
    --repo) REPO_URL="$2"; shift 2 ;;
    --ref) REF="$2"; shift 2 ;;
    --job) JOB="$2"; shift 2 ;;
    --accept-eula) EULA=1; shift ;;
    --tag) TAG_OVERRIDE="$2"; shift 2 ;;
    --workdir) WORKDIR="$2"; shift 2 ;;
    --push-branch) PUSH_BRANCH="$2"; shift 2 ;;
    --no-push) NO_PUSH=1; shift ;;
    --check-only) CHECK_ONLY=1; shift ;;
    --detach) DETACH=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; usage >&2; exit 10 ;;
  esac
done
[ -n "$REPO_URL" ] && [ -n "$JOB" ] || { echo "--repo and --job are required" >&2; usage >&2; exit 10; }
if [ "$EULA" != 1 ] && [ "$CHECK_ONLY" != 1 ]; then
  echo "Isaac Sim requires accepting the NVIDIA EULA. Read it, then pass --accept-eula." >&2
  exit 10
fi

mkdir -p "$WORKDIR"
WORKDIR="$(cd "$WORKDIR" && pwd)"

if [ "$DETACH" = 1 ]; then
  REST=()
  for a in "${ARGS[@]}"; do [ "$a" = "--detach" ] || REST+=("$a"); done
  [ -f "$0" ] || { echo "--detach needs the script saved to a file (not piped)" >&2; exit 10; }
  setsid nohup bash "$0" "${REST[@]}" > "$WORKDIR/detached.out" 2>&1 < /dev/null &
  echo "started in background (pid $!). Follow: tail -f $WORKDIR/bootstrap-*.log"
  exit 0
fi

RUN_ID="$(date -u +%Y%m%dT%H%M%SZ)"
LOG="$WORKDIR/bootstrap-$RUN_ID.log"
exec > >(tee -a "$LOG") 2>&1

T0=$SECONDS
REPO_DIR="$WORKDIR/repo-$RUN_ID"
RUNDIR="" CNAME="isaacjob_$RUN_ID" DOCKER="docker" HAVE_FFMPEG=0 FFMPEG_PID="" IMAGE="" DIGEST=""
JOB_SESSION_DIR="" JOB_T_PUSH=180 GPU_LINE="" RUN_RC=""

phase() { echo; echo "=== [$(date -u +%H:%M:%SZ) +$((SECONDS - T0))s] $*"; }
die() { local code="$1"; shift; echo "FATAL: $*" >&2; exit "$code"; }
can_sudo() { command -v sudo >/dev/null && sudo -n true 2>/dev/null; }

CLONE_TIMEOUT_S=300                          # fixed: the job file is not readable before the clone (= jobfile.CLONE_TIMEOUT_S)
export GIT_TERMINAL_PROMPT=0
export GIT_SSH_COMMAND="ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new -o ConnectTimeout=20"

# ---------------------------------------------------------------- finalize (always runs)

encode_videos() {
  local vj d fps pattern mp4
  for vj in "$RUNDIR"/tasks/*/video.json; do
    [ -f "$vj" ] || continue
    d="$(dirname "$vj")"
    fps="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["fps"])' "$vj")"
    pattern="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["frames"])' "$vj")"
    mp4="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["mp4"])' "$vj")"
    if [ "$HAVE_FFMPEG" = 1 ] && timeout 600 ffmpeg -nostdin -y -loglevel error -framerate "$fps" -i "$d/$pattern" \
         -c:v libx264 -pix_fmt yuv420p -crf 23 -movflags +faststart "$d/$mp4"; then
      echo "encoded $d/$mp4 ($(du -h "$d/$mp4" | cut -f1))"
    else
      echo "VIDEO NOT ENCODED for $d (ffmpeg missing or failed); frames kept in $WORKDIR only" | tee "$d/VIDEO_NOT_ENCODED.txt"
      tar -czf "$WORKDIR/frames_$(basename "$d")_$RUN_ID.tar.gz" -C "$d" frames || true
    fi
    rm -rf "$d/frames"                        # never commit frame dumps
  done
}

own_results() {
  # Files written by the container may belong to another uid; make them ours so we can edit and commit.
  [ -d "$RUNDIR" ] || return 0
  if [ -n "$(find "$RUNDIR" ! -user "$(id -u)" -print -quit 2>/dev/null)" ]; then
    if can_sudo; then
      sudo -n chown -R "$(id -u):$(id -g)" "$RUNDIR"
    elif [ -n "$IMAGE" ]; then
      timeout 120 $DOCKER run --rm -u 0 -v "$RUNDIR":/out --entrypoint chown "$IMAGE" -R "$(id -u):$(id -g)" /out
    fi
  fi
}

write_host_json() {
  RUN_RC="$1" python3 - "$RUNDIR/host.json" <<'PY'
import json, os, sys
keys = ["RUN_ID", "REPO_URL", "REF", "COMMIT", "JOB", "IMAGE", "DIGEST", "GPU_LINE", "RUN_RC", "ELAPSED_S", "HOST"]
json.dump({k.lower(): os.environ.get(k) for k in keys}, open(sys.argv[1], "w"), indent=2)
PY
}

finalize() {
  local rc=$?
  set +e
  trap - EXIT
  [ -n "$FFMPEG_PID" ] && kill "$FFMPEG_PID" 2>/dev/null
  $DOCKER rm -f "$CNAME" >/dev/null 2>&1
  if [ -z "$RUNDIR" ] || [ ! -d "$RUNDIR" ]; then
    phase "finished before any results existed (exit $rc). Log: $LOG"
    exit "$rc"
  fi
  phase "finalize (exit code so far: $rc)"
  own_results
  encode_videos
  export RUN_ID REPO_URL REF JOB IMAGE DIGEST GPU_LINE ELAPSED_S=$((SECONDS - T0)) HOST="$(hostname)"
  export COMMIT="$(git -C "$REPO_DIR" rev-parse HEAD 2>/dev/null)"
  write_host_json "$rc"
  cp "$LOG" "$RUNDIR/bootstrap.log"
  echo "results size: $(du -sh "$RUNDIR" | cut -f1)"

  local pushed=0 rel tarball
  rel="${RUNDIR#"$REPO_DIR"/}"
  tarball="$WORKDIR/results_${JOB_SESSION_DIR}_$RUN_ID.tar.gz"
  tar -czf "$tarball" -C "$REPO_DIR" "$rel"
  if [ "$NO_PUSH" = 0 ]; then
    local br="${PUSH_BRANCH:-results/${JOB_SESSION_DIR}-$RUN_ID}"
    (
      cd "$REPO_DIR" &&
      git checkout -q -b "$br" &&
      git add -- "$rel" &&
      git -c user.name="${GIT_AUTHOR_NAME:-isaac-sim job}" -c user.email="${GIT_AUTHOR_EMAIL:-isaac-sim-job@localhost}" \
          commit -q -m "results: $JOB_SESSION_DIR run $RUN_ID (exit $rc)" -m "Job $JOB, image $IMAGE ${DIGEST:+($DIGEST)}, GPU $GPU_LINE." &&
      timeout "$JOB_T_PUSH" git push -q -u origin "$br"
    ) && pushed=1
    if [ "$pushed" = 1 ]; then
      echo "pushed: branch $br, $(git -C "$REPO_DIR" rev-parse --short HEAD)"
    else
      echo "PUSH FAILED." >&2
      [ "$rc" = 0 ] || [ "$rc" = 1 ] && rc=20
    fi
  fi
  phase "done in $((SECONDS - T0)) s, exit $rc"
  echo "summary: $RUNDIR/summary.md"
  [ -f "$RUNDIR/summary.md" ] && cat "$RUNDIR/summary.md"
  if [ "$pushed" = 1 ]; then
    echo ">>> Results are pushed. The instance can be deleted."
  else
    echo ">>> Results are NOT pushed. Copy them off before deleting the instance:"
    echo ">>>   scp <this-instance>:$tarball ."
  fi
  exit "$rc"
}
trap finalize EXIT

# ---------------------------------------------------------------- host checks

phase "host checks"
for c in git timeout python3 nvidia-smi tar; do command -v "$c" >/dev/null || die 10 "missing command: $c"; done
command -v docker >/dev/null || die 10 "missing command: docker"
if ! docker info >/dev/null 2>&1; then
  if can_sudo && sudo -n docker info >/dev/null 2>&1; then DOCKER="sudo -n docker"; else die 10 "docker daemon not reachable"; fi
fi
GPU_LINE="$(timeout 30 nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader | head -n1)" \
  || die 10 "nvidia-smi failed"
echo "GPU: $GPU_LINE"
$DOCKER info --format '{{json .Runtimes}}' 2>/dev/null | grep -qi nvidia \
  || echo "WARNING: no 'nvidia' docker runtime listed; --gpus may still work through CDI"
if ! python3 -c 'import yaml' 2>/dev/null; then
  echo "installing python3-yaml"
  { can_sudo && timeout 300 sudo -n env DEBIAN_FRONTEND=noninteractive apt-get install -y -q python3-yaml; } \
    || timeout 300 python3 -m pip install --user -q PyYAML || die 10 "PyYAML unavailable on the host"
fi

# ---------------------------------------------------------------- clone + job

phase "clone $REPO_URL ($REF)"
timeout "$CLONE_TIMEOUT_S" git clone -q --depth 1 --branch "$REF" "$REPO_URL" "$REPO_DIR" || die 11 "git clone failed or timed out"
echo "commit $(git -C "$REPO_DIR" rev-parse HEAD)"

# The copy of this script on the instance can be older than the repo's. Run the repo's version instead, so
# the bootstrap always matches the runner it starts. Once only: the re-run's $0 is the repo copy itself.
REPO_BOOTSTRAP="$REPO_DIR/scripts/gpu/bootstrap.sh"
if [ -z "${BOOTSTRAP_REEXEC:-}" ] && [ -f "$REPO_BOOTSTRAP" ] && ! cmp -s "$0" "$REPO_BOOTSTRAP"; then
  phase "this bootstrap.sh differs from the repo's copy at $REF: re-running the repo's version (new log file)"
  export BOOTSTRAP_REEXEC=1
  trap - EXIT
  sleep 1                                    # the re-run's RUN_ID (seconds) must differ from this one
  exec bash "$REPO_BOOTSTRAP" "${ARGS[@]}"
fi
[ -f "$REPO_DIR/$JOB" ] || die 12 "job file not found in the repo: $JOB"

phase "validate $JOB"
SHELL_VARS="$(python3 "$REPO_DIR/scripts/gpu/jobfile.py" shell "$REPO_DIR/$JOB" --repo "$REPO_DIR")" || die 12 "invalid job file"
eval "$SHELL_VARS"
[ -n "$TAG_OVERRIDE" ] && JOB_TAG="$TAG_OVERRIDE"
IMAGE="$JOB_IMAGE:$JOB_TAG"
echo "job $JOB_NAME -> $JOB_SESSION_DIR; image $IMAGE; budget $JOB_BUDGET_S s"

if [ -n "$JOB_REJECT_GPUS" ] && echo "$GPU_LINE" | grep -Eq "$JOB_REJECT_GPUS"; then
  die 10 "GPU '$GPU_LINE' is on the job's reject list ($JOB_REJECT_GPUS): pick an RTX-capable instance (e.g. L40S, L4, A10G, RTX 6000 Ada)"
fi
if [ -n "$JOB_MIN_DRIVER" ]; then
  DRV="$(echo "$GPU_LINE" | cut -d, -f2 | tr -d ' ')"
  [ "$(printf '%s\n%s\n' "$JOB_MIN_DRIVER" "$DRV" | sort -V | head -n1)" = "$JOB_MIN_DRIVER" ] \
    || die 10 "driver $DRV < required $JOB_MIN_DRIVER"
fi
DROOT="$($DOCKER info --format '{{.DockerRootDir}}' 2>/dev/null || echo /var/lib/docker)"
FREE_GB="$(df -BG --output=avail "$DROOT" 2>/dev/null | tail -n1 | tr -dc '0-9')"
echo "free disk at $DROOT: ${FREE_GB:-?} GB (need $JOB_MIN_DISK_GB)"
[ -z "$FREE_GB" ] || [ "$FREE_GB" -ge "$JOB_MIN_DISK_GB" ] || die 10 "not enough disk for the image"

RUNDIR="$REPO_DIR/results/$JOB_SESSION_DIR/$RUN_ID"
mkdir -p "$RUNDIR"
python3 "$REPO_DIR/scripts/gpu/jobfile.py" resolve "$REPO_DIR/$JOB" --repo "$REPO_DIR" --out "$RUNDIR/job.resolved.json" \
  || die 12 "could not resolve the job"

if [ "$CHECK_ONLY" = 1 ]; then
  phase "check-only: host, clone and job are OK; stopping before the pull"
  rm -rf "$RUNDIR"; RUNDIR=""
  exit 0
fi

# ---------------------------------------------------------------- pull (+ ffmpeg in parallel)

if ! command -v ffmpeg >/dev/null; then
  if can_sudo; then
    ( timeout 600 sudo -n env DEBIAN_FRONTEND=noninteractive sh -c 'apt-get update -q && apt-get install -y -q ffmpeg' ) \
      > "$WORKDIR/ffmpeg-install.log" 2>&1 &
    FFMPEG_PID=$!
  else
    echo "WARNING: no ffmpeg and no sudo: the sweep will not be encoded to MP4"
  fi
fi

if [ -n "${NGC_API_KEY:-}" ]; then
  phase "docker login nvcr.io"
  printf '%s' "$NGC_API_KEY" | timeout 60 $DOCKER login nvcr.io --username '$oauthtoken' --password-stdin >/dev/null \
    || die 13 "docker login to nvcr.io failed"
fi

phase "pull $IMAGE (timeout ${JOB_T_PULL}s)"
if ! timeout "$JOB_T_PULL" $DOCKER pull -q "$IMAGE" > "$WORKDIR/pull.out" 2>&1; then
  cat "$WORKDIR/pull.out"
  if grep -Eqi "manifest unknown|not found" "$WORKDIR/pull.out"; then
    die 13 "tag not found: check the Isaac Sim tags on the NGC catalog and rerun with --tag <tag>"
  fi
  die 13 "docker pull failed or timed out"
fi
DIGEST="$($DOCKER image inspect --format '{{index .RepoDigests 0}}' "$IMAGE" 2>/dev/null || true)"
echo "image $IMAGE $DIGEST"

if [ -n "$FFMPEG_PID" ]; then wait "$FFMPEG_PID" || echo "WARNING: ffmpeg install failed (see $WORKDIR/ffmpeg-install.log)"; FFMPEG_PID=""; fi
command -v ffmpeg >/dev/null && HAVE_FFMPEG=1

# ---------------------------------------------------------------- run

phase "run job in container (timeout ${JOB_T_RUN}s)"
chmod -R a+rwX "$RUNDIR"                     # the container user may not be us

# One Isaac Sim process per task (run_job.py --one-task --resume). In Isaac Sim 6.2 an app.update() after a
# physics task's teardown hung repeatedly in session 1; a fresh process per task avoids that and costs ~35 s of
# startup per task. A task that hangs anyway is killed by the runner watchdog and retried once in a new
# process. The loop stops when nothing is pending, at the timeouts_s.run deadline, or when a process records
# nothing (for example a startup failure). python.sh may map the runner's exit code 3 to 1, so decisions
# read run.json.
run_state() {
  # prints: <pending tasks> <progress signature> <job task count> <last row was a TIMEOUT: 1/0>
  python3 - "$RUNDIR/run.json" "$RUNDIR/job.resolved.json" <<'PY' 2>/dev/null || echo "0 err 0 0"
import json, os, sys
job = json.load(open(sys.argv[2]))
run = json.load(open(sys.argv[1])) if os.path.exists(sys.argv[1]) else {"tasks": []}
rows = run.get("tasks", [])
by_id = {t["id"]: t for t in rows}
pending = sum(1 for t in job["tasks"] if t["id"] not in by_id          # same rule as run_job.pending_tasks
              or (by_id[t["id"]]["status"] == "TIMEOUT" and by_id[t["id"]].get("attempt", 1) < 2))
sig = f"{len(rows)}-{sum(t.get('attempt', 1) for t in rows)}"
timeout = int(bool(rows) and rows[-1].get("status") == "TIMEOUT")
print(pending, sig, len(job["tasks"]), timeout)
PY
}

RUN_DEADLINE=$((SECONDS + JOB_T_RUN)) LAUNCH=0 RC=1
read -r PENDING SIG N_TASKS _ < <(run_state | tr -d '\015')
MAX_LAUNCHES=$((2 * N_TASKS + 1))
while [ "$PENDING" -gt 0 ]; do
  LEFT=$((RUN_DEADLINE - SECONDS))
  if [ "$LEFT" -le 120 ]; then echo "run budget (timeouts_s.run) used up: $PENDING task(s) not run"; break; fi
  if [ "$LAUNCH" -ge "$MAX_LAUNCHES" ]; then echo "stopping after $LAUNCH processes: $PENDING task(s) not run"; break; fi
  LAUNCH=$((LAUNCH + 1))
  phase "process $LAUNCH: next of $PENDING pending task(s)"
  set +e
  timeout --kill-after=30 "$LEFT" $DOCKER run --rm --name "$CNAME" --gpus all --network host \
    -e ACCEPT_EULA=Y -e OMNI_KIT_ACCEPT_EULA=YES \
    -v "$REPO_DIR":/work:ro -v "$RUNDIR":/out:rw \
    --entrypoint bash "$IMAGE" \
    -c 'test -x "$1" || { echo "FATAL: $1 not found in the image (set container.python in the job)"; exit 2; }; exec "$@"' \
    _ "$JOB_PYTHON" /work/scripts/gpu/run_job.py --job /out/job.resolved.json --repo /work --out /out \
    --resume --one-task
  RC=$?
  set -e
  if [ "$RC" = 124 ] || [ "$RC" = 137 ]; then
    echo "container run hit the ${JOB_T_RUN}s timeout"
    $DOCKER kill "$CNAME" >/dev/null 2>&1 || true
    RC=124
    break
  fi
  $DOCKER rm -f "$CNAME" >/dev/null 2>&1 || true
  read -r PENDING NEW_SIG _ WAS_TIMEOUT < <(run_state | tr -d '\015')   # Windows test runs print CRLF
  if [ "$NEW_SIG" = "$SIG" ]; then
    echo "process $LAUNCH recorded no task (exit $RC; startup failed?): stopping with $PENDING task(s) not run"
    break
  fi
  SIG="$NEW_SIG"
  [ "$WAS_TIMEOUT" = 1 ] && echo "a task hit the runner watchdog; it is retried once in a fresh process"
done
echo "runner exit code: $RC"
exit "$RC"                                   # finalize encodes, commits and pushes
