from __future__ import annotations

import shlex
from pathlib import Path


# Double-colon so it never collides with a real shell command or a program's
# own `:` commands (vim `:qa!`, etc.). A single line starting with `::` is not a
# valid shell command, so the web terminal can safely claim it for meta commands
# while everything else is passed through to the shell/program unchanged.
META_COMMAND_PREFIX = "::"
SHELL_COMMAND_NAME = "carrot"
CLI = Path(__file__).resolve().parents[5] / "rust/bin/openpilot-carrot-command"


def translate_meta_command(line: str) -> str | None:
  """Translate a web-terminal-only meta command into the fixed CLI bridge."""
  stripped = str(line or "").strip()
  if not stripped.startswith(META_COMMAND_PREFIX):
    return None

  command_line = stripped[len(META_COMMAND_PREFIX):].strip() or "help"
  return shlex.join([str(CLI), "--line", command_line])


def shell_function_definition() -> str:
  """Return a shell-native command backed by the same registered handlers."""
  command = shlex.quote(str(CLI))
  return (
    f"{SHELL_COMMAND_NAME}() {{ "
    f"{command} \"$@\"; "
    f"}}; export -f {SHELL_COMMAND_NAME}"
  )
