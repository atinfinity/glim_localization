#!/bin/bash
# Sourced by scripts/sim_eval.sh, sim/scripts/record.sh and sim/scripts/localize.sh: the world of a run comes
# from SIM_WORLD (docs/sim_eval.md, "Second world"). Unset, it is the room, so every command is the one of
# the room. An unknown name is refused before anything runs.
#   sim_eval_room  sim/worlds/sim_eval_room.sdf (default)
#   sim_eval_yard  sim/worlds/sim_eval_yard.sdf (60 m x 40 m, one-thread map compile and replay)
SIM_WORLD_DEFAULT=sim_eval_room
SIM_WORLDS=(sim_eval_room sim_eval_yard)

# True (0) for every world except the room: such a run compiles the map and replays with one thread.
sim_world_one_thread() {
  [[ "${sim_world}" != "${SIM_WORLD_DEFAULT}" ]]
}

# Sets sim_world (also the name of the world inside the SDF). Returns 1 for an unknown name.
sim_world_select() {
  local requested="${SIM_WORLD:-${SIM_WORLD_DEFAULT}}" known
  for known in "${SIM_WORLDS[@]}"; do
    if [[ "${requested}" == "${known}" ]]; then
      sim_world="${requested}"
      return 0
    fi
  done
  echo "FAIL: unknown SIM_WORLD '${requested}' (known: ${SIM_WORLDS[*]})" >&2
  return 1
}
