# Sourced by the other scripts. conda_python <env-name> prints that conda env's python
# (found through `conda`, wherever it is installed), or the python on PATH if there is no such env.
conda_python() {
  local conda_bin="${CONDA_EXE:-$(command -v conda || true)}" base
  if [[ -n "$conda_bin" ]]; then
    base="$("$conda_bin" info --base 2>/dev/null || true)"
    if [[ -x "$base/envs/$1/bin/python" ]]; then
      echo "$base/envs/$1/bin/python"
      return
    fi
  fi
  command -v python || command -v python3
}
