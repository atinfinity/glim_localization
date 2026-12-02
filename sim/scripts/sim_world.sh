#!/bin/bash
# Sourced by scripts/sim_eval.sh, sim/scripts/record.sh and sim/scripts/localize.sh: the world of a run comes
# from SIM_WORLD (docs/sim_eval.md, "Second world"). Unset, it is the room, so every command is the one of
# the room. An unknown name is refused before anything runs.
#   sim_eval_room  sim/worlds/sim_eval_room.sdf (default)
#   sim_eval_yard  sim/worlds/sim_eval_yard.sdf (60 m x 40 m, one-thread map compile and replay)
#   sim_eval_yard_mesh  the yard with one mesh piece (STL generated under out/sim_meshes, sim_world_prepare)
#   sim_eval_yard_loop  the yard with a closed-loop run of 600 s (SIM_DURATION=600; the long-run memory check)
#   sim_eval_yard_loop_1h  the same loop for 3600 s (SIM_DURATION=3600): loop_world.py writes it under out/sim_worlds
#   sim_eval_yard_map  the yard with a lap and a half in the opposite direction, ending at rest (SIM_DURATION=205; the map of GLIM in issue 147)
#   sim_eval_corridor  a lobby and a plain corridor of 207.5 m, a turn in place, then driven straight; 124 s (SIM_DURATION=124; issue 145)
#   sim_eval_corridor_feat  the corridor with pillars every 10 m along its walls, the same run (SIM_DURATION=124; its control)
#   sim_eval_yard_spin  the yard with spins in place and shakes while driving at peak yaw rates up to 3 rad/s (SIM_DURATION=105; issue 145)
SIM_WORLD_DEFAULT=sim_eval_room
SIM_WORLDS=(sim_eval_room sim_eval_yard sim_eval_yard_mesh sim_eval_yard_loop sim_eval_yard_loop_1h sim_eval_yard_map
  sim_eval_corridor sim_eval_corridor_feat sim_eval_yard_spin)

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

# The SDF of the world: a path relative to the repository, or an absolute one for a generated world (sim_world_prepare).
sim_world_sdf() {
  if [[ "${sim_world}" == sim_eval_yard_loop_1h ]]; then
    echo "/ws/out/sim_worlds/${sim_world}.sdf"
  else
    echo "sim/worlds/${sim_world}.sdf"
  fi
}

# Writes the files a world needs and does not ship (the STL of the mesh world, the SDF of the 3600 s loop) to out/,
# where the world file names /ws/out/sim_meshes. Needs sim_world_select first and python3; runs inside the simulation image.
sim_world_prepare() {
  if [[ "${sim_world}" == sim_eval_yard_loop_1h ]]; then
    local here
    here="$(dirname "${BASH_SOURCE[0]}")"
    mkdir -p /ws/out/sim_worlds || return 1
    python3 "${here}/loop_world.py" "${here}/../worlds/sim_eval_yard_loop.sdf" "$(sim_world_sdf)" --name "${sim_world}" --duration 3600 > /dev/null || return 1
    return 0
  fi
  [[ "${sim_world}" == sim_eval_yard_mesh ]] || return 0
  python3 "$(dirname "${BASH_SOURCE[0]}")/mesh_piece.py" write /ws/out/sim_meshes > /dev/null || return 1
  # a missing STL is not caught later: sdf2map only warns and writes the map of the yard without the piece
  [[ -s /ws/out/sim_meshes/yard_piece.stl ]] || { echo "sim_world_prepare: /ws/out/sim_meshes/yard_piece.stl is missing or empty" >&2; return 1; }
}
