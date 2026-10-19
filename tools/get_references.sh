#!/usr/bin/env bash
# Acquisition only. Existing checkouts are inspected and never modified.
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
reference_dir="$(dirname -- "$project_dir")/references"
mkdir -p "$reference_dir"
retrieve() {
  local name="$1" url="$2" revision="$3" recursive="$4"
  local destination="$reference_dir/$name"
  if [[ -e "$destination" ]]; then
    git -C "$destination" status --short
    git -C "$destination" rev-parse HEAD
    git -C "$destination" submodule status --recursive
    if [[ "$(git -C "$destination" rev-parse HEAD)" != "$revision" ]]; then
      printf 'Existing %s is at a different revision; preserved. Audit it separately.\n' "$destination" >&2
      return 1
    fi
    return
  fi
  if [[ "$recursive" == true ]]; then
    git clone --recurse-submodules "$url" "$destination"
  else
    git clone "$url" "$destination"
  fi
  git -C "$destination" checkout --detach "$revision"
  if [[ "$recursive" == true ]]; then
    git -C "$destination" submodule update --init --recursive
  fi
  git -C "$destination" status --short
  git -C "$destination" submodule status --recursive
}
retrieve pb2025_sentry_nav https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav.git 12c4da5318e114044c9d897dd7044b33470f14ff true
retrieve rmu_gazebo_simulator https://github.com/SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator.git b42d7832500e5a9ad31a09c2edc7bc4fe5b5ce03 false
retrieve purdue_auto_aiming https://github.com/PurdueRM/auto-aiming.git c1c8eb13da6918eda0b01e65ecdb149c9527bcec false
