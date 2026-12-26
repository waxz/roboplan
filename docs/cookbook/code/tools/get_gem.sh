#!/usr/bin/env bash
# Fetch the header-only C++ core of gym-electric-motor (fork waxz/gym-electric-motor, MIT licence), pinned, for the
# joint-motor simulation in chapter 27 (RobStride datasheet models, FOC drive, joint bench).
#
#   ./tools/get_gem.sh      -> code/out/gem/cpp/include/gem/   (CMake finds it there; GEM_CPP_DIR overrides)
set -eu
here="$(cd "$(dirname "$0")/.." && pwd)"
dst="$here/out/gem"; rev="${GEM_REV:-c968482}"
if [ ! -d "$dst/.git" ]; then
  git clone --filter=blob:none --sparse https://github.com/waxz/gym-electric-motor.git "$dst"
  git -C "$dst" sparse-checkout set cpp
fi
git -C "$dst" fetch -q origin
git -C "$dst" checkout -q "$rev"
echo "gym-electric-motor C++ core at $(git -C "$dst" rev-parse --short HEAD): $dst/cpp/include"
