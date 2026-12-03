# husky_nav_robot env hook (sourced by <workspace>/devel/setup.sh): prepends <workspace>/pydeps to PYTHONPATH.
# pydeps holds the Python packages Ubuntu 20.04 / Noetic do not provide (deploy/requirements-robot.txt, installed by
# deploy/install_robot.sh with pip --target); the system python and ~/.local stay untouched.
_husky_nav_pydeps="$(cd "$CATKIN_ENV_HOOK_WORKSPACE/.." 2>/dev/null && pwd)/pydeps"
if [ -d "$_husky_nav_pydeps" ]; then
  case ":${PYTHONPATH:-}:" in
    *":$_husky_nav_pydeps:"*) ;;
    *) export PYTHONPATH="$_husky_nav_pydeps${PYTHONPATH:+:$PYTHONPATH}" ;;
  esac
fi
# the GUI's Flask stack (deploy/requirements-gui.txt): only a variable, NOT on PYTHONPATH (nav_gui_node puts it first on
# its own sys.path when the system Flask / Flask-SocketIO are missing; every other process keeps the system packages)
if [ -d "$_husky_nav_pydeps/../pydeps_gui" ]; then
  export HUSKY_NAV_PYDEPS_GUI="$(cd "$_husky_nav_pydeps/../pydeps_gui" && pwd)"
fi
unset _husky_nav_pydeps
