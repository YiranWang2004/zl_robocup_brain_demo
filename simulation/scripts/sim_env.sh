# Shared by simulation launchers. Keep supporting manually configured machines.
sim_home=${ZL_SIM_HOME:-"$HOME/.local/share/zl-rcss-sim"}
if [[ -z ${ZL_SIM_HOME:-} && ! -f "$sim_home/env.sh" ]]; then
  sim_home="$HOME/.local/share/zl-rcss"
fi
if [[ -f "$sim_home/env.sh" ]]; then
  saved_runtime=${ZL_RUNTIME:-}
  source "$sim_home/env.sh"
  if [[ -n "$saved_runtime" ]]; then export ZL_RUNTIME="$saved_runtime"; fi
  unset saved_runtime
fi
