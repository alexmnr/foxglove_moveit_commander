#!/usr/bin/env zsh
set -eu

# Keep the Foxglove CLI options available for custom output paths.
if (( $# )); then
  exec foxglove-extension package "$@"
fi

release_dir=release
archive="$release_dir/moveit_commander-${npm_package_version}.foxe"
mkdir -p -- "$release_dir"
staging_dir=$(mktemp -d "$release_dir/.package.XXXXXXXX")
trap 'rm -rf -- "$staging_dir"' EXIT

foxglove-extension package --out "$staging_dir/${archive:t}"
mv -f -- "$staging_dir/${archive:t}" "$archive"

for previous in "$release_dir"/moveit_commander-*.foxe(N.); do
  if [[ "$previous" != "$archive" ]]; then
    rm -- "$previous"
  fi
done

print -r -- "Packaged $archive"
