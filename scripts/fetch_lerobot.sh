#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
revision="$(cat dependencies/lerobot.commit)"
if [[ -e dependencies/lerobot ]]; then
  echo 'dependencies/lerobot already exists; refusing to overwrite it.' >&2
  exit 1
fi
git clone https://github.com/huggingface/lerobot.git dependencies/lerobot
git -C dependencies/lerobot checkout --detach "$revision"
git -C dependencies/lerobot apply --check ../lerobot-python310.patch
git -C dependencies/lerobot apply ../lerobot-python310.patch
