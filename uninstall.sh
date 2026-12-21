#!/usr/bin/env zsh
set -eu

node <<'JS'
const { readdirSync, readFileSync, rmSync } = require("node:fs");
const { homedir } = require("node:os");
const { join } = require("node:path");

const homeDirectories = [
  homedir(),
  join(homedir(), "snap", "foxglove-studio", "current"),
];

let removed = false;
for (const home of homeDirectories) {
  const extensions = join(home, ".foxglove-studio", "extensions");
  let entries;
  try {
    entries = readdirSync(extensions, { withFileTypes: true });
  } catch (error) {
    if (error.code === "ENOENT") continue;
    throw error;
  }

  for (const entry of entries) {
    if (!entry.isDirectory()) continue;
    const directory = join(extensions, entry.name);
    let manifest;
    try {
      manifest = JSON.parse(readFileSync(join(directory, "package.json"), "utf8"));
    } catch (error) {
      if (error.code === "ENOENT" || error instanceof SyntaxError) continue;
      throw error;
    }

    if (typeof manifest?.publisher !== "string" || typeof manifest.name !== "string") continue;
    const publisher = manifest.publisher.toLowerCase().replace(/\W+/g, "");
    if (publisher !== "alexanderminor" || manifest.name.toLowerCase() !== "moveit_commander") {
      continue;
    }

    rmSync(directory, { recursive: true, force: true });
    removed = true;
    console.log(`Removed ${directory}`);
  }
}

console.log(removed
  ? "Restart Foxglove Desktop if it is already running."
  : "MoveIt Commander is already uninstalled.");
JS
