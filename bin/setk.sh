# Use: ./fr3 setk [mode] <k_pos> <k_rot>      e.g.  ./fr3 setk real 600 20
# Sets task.k_pos_{x,y,z} and task.k_rot_{x,y,z} of the running cartesian_impedance_controller live (no restart).
# Whole numbers are fine (converted to doubles, which ros2 param set insists on). Rejects non-numbers and values
# above the ceiling of lab_config.py (STIFFNESS_CEILING["scripts"]) without touching anything. Lost on a stack restart: write final values into controllers_real.yaml.
setk() {
  local kp kr a re='^[0-9]+([.][0-9]+)?$'
  [[ $1 =~ $re && $2 =~ $re ]] || { echo "usage: setk <k_pos> <k_rot>   (positive numbers); nothing was changed"; return 1; }
  kp=$(printf '%.1f' "$1") kr=$(printf '%.1f' "$2")
  # ceilings from lab_config.STIFFNESS_CEILING["scripts"]; if lab_config.py cannot be read (a typo, impossible
  # numbers: it refuses to load) setk refuses too, like everything else, instead of guessing 900/60
  # the OSC mode has its own ceiling row (the gains act on the operational-space mass there)
  local row=scripts
  ros2 param get /cartesian_impedance_controller use_operational_space 2>/dev/null | grep -q True && row=osc
  local py="import lab_config as C; print(*C.STIFFNESS_CEILING['$row'])"
  ceil=$(PYTHONPATH=/ws_override/config:/opt/asu_fr3/config python3 -c "$py" 2>/dev/null) || {
    echo "refusing: config/lab_config.py does not load: $(PYTHONPATH=/ws_override/config:/opt/asu_fr3/config python3 -c "$py" 2>&1 | tail -1)"; return 1; }
  read -r cp cr <<< "$ceil"
  awk -v p="$kp" -v r="$kr" -v a="$cp" -v b="$cr" 'BEGIN{exit !(p>a || r>b)}' && { echo "refusing: above the $row stiffness ceiling $cp N/m / $cr Nm/rad (lab_config.py STIFFNESS_CEILING; VR: 30); nothing was changed"; return 1; }
  for a in x y z; do
    ros2 param set /cartesian_impedance_controller task.k_pos_$a "$kp" 2>&1 | grep -q successful || { echo "FAILED to set k_pos_$a (stopping)"; return 1; }
  done
  for a in x y z; do
    ros2 param set /cartesian_impedance_controller task.k_rot_$a "$kr" 2>&1 | grep -q successful || { echo "FAILED to set k_rot_$a (stopping)"; return 1; }
  done
  echo "gains set: k_pos $kp  k_rot $kr"
}
