# Source this in every terminal of the workstation that talks to the REAL robot: ROS domain 85, SUBNET discovery.
#   source <path to>/lbr-med-stack/live_env.sh
# The FRI driver itself runs on the robot PC (docs/06). For a mock, do not source this; use domain 86.
# A separate driver build can lie on top of install/: the folder in LBR_OVERLAY, or overlays/live-signals when it exists.
# Everything is checked first: if something is missing, the terminal stays as it was.
_lbr_stack="$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
_lbr_overlay="${LBR_OVERLAY:-}"
if [ -z "$_lbr_overlay" ] && [ -d "$_lbr_stack/overlays/live-signals" ]; then
  _lbr_overlay="$_lbr_stack/overlays/live-signals"
fi
_lbr_missing=""
for _lbr_file in /opt/ros/jazzy/setup.bash "$_lbr_stack/install/local_setup.bash" ${_lbr_overlay:+"$_lbr_overlay/install/local_setup.bash"}; do
  if [ ! -f "$_lbr_file" ]; then _lbr_missing="$_lbr_file"; break; fi
done
if [ -n "$_lbr_missing" ]; then
  echo "live_env.sh: NOT set up for the robot. Missing: $_lbr_missing (not installed, or not built yet)" >&2
  unset _lbr_stack _lbr_overlay _lbr_missing _lbr_file
  return 1 2>/dev/null || exit 1
fi
source /opt/ros/jazzy/setup.bash
source "$_lbr_stack/install/local_setup.bash"
unset LBR_GENERATED_PYTHON
if [ -n "$_lbr_overlay" ]; then
  source "$_lbr_overlay/install/local_setup.bash"
  export LBR_GENERATED_PYTHON="$_lbr_overlay/build/lbr_fri_ros2/acquisition/generated"
else
  echo "live_env.sh: set up without a recording driver build (only the driver's own recordings need it)"
fi
unset _lbr_stack _lbr_overlay _lbr_missing _lbr_file
export ROS_DOMAIN_ID=85
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export RCUTILS_COLORIZED_OUTPUT=0
unset ROS_LOCALHOST_ONLY LBR_RECORDING_DIRECTORY LBR_RECORDING_DURATION_SECONDS LBR_RECORDING_CONFIG
