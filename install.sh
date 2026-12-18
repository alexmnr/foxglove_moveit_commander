#!/usr/bin/env zsh
set -e

script_path=${0:A}
cd -- "${script_path:h}"
npm ci --no-audit --no-fund
# The Foxglove installer builds the extension and replaces its previous local version.
npm run local-install
print 'Reopen Foxglove Desktop if it is already running.'
