const fs = require("node:fs");
const path = require("node:path");

const built = path.join(__dirname, "..", "dist");

// gh-pages names every old file in one command, which Windows refuses for as many as the houses have.
module.exports = ({ cwd }) => {
  for (const entry of fs.readdirSync(cwd, { recursive: true, withFileTypes: true })) {
    const file = path.relative(cwd, path.join(entry.parentPath ?? entry.path, entry.name));
    if (!entry.isFile() || file.startsWith(".git") || fs.existsSync(path.join(built, file))) continue;
    fs.rmSync(path.join(cwd, file));
  }
};
