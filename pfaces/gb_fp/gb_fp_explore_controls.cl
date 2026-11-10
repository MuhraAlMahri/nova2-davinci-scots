// Checks if a control u is admissible for state x by looking up the flags in XU_bags_local
inline bool is_u_admissible(__global xu_bags_t* XU_bags_local, ulong x_flat, ulong u_flat) {
  const symbolic_t xu_idx = (u_flat - GLOBAL_OFFSET_Y) + (x_flat - GLOBAL_OFFSET_X)*PROCESS_WIDTH_Y;
  if(XU_bags_local[xu_idx].flags & 0b00000001) {
    return true;
  }
  return false;
}

/* a memory bag used for the local computation during space exploration */
typedef struct __attribute__((packed)) explorer_scratchpad {
  uint simulate_initial_state;                              // Size  1. Flag (0,+) indicating whether we need to simulate the initial state and control actions before exploration, or not.
  uint initial_control;                                     // Size  1. Flat index of the control action to be used for simulating the initial state.
  uint frontier_states[PROCESS_WIDTH_X];                    // Size: |X|. Always expanding list of states to explore controls from. Starts with one state x_init in frontier_states[0].
  uint frontier_states_carryover_inputs[PROCESS_WIDTH_X];   // Size: |X|. The original-input (input applied to x_init) carried over as we explore (used to avoid back-tracking when we find target).
  uint new_admissible_controls[PROCESS_WIDTH_Y];            // Size: |U|. A list of flags (0,+) indicating u \in U is admissible for x_init.
  uint states_visited_flags[PROCESS_WIDTH_X];               // Size: |X|. Flags (0,+) indicating if a state has been visited.
  uint new_frontier_counter[1];                             // Size: 1. Counter for the number of new frontier states added in this exploration round.
  uint frontier_states_start;                               // Size: 1. The start index in frontier_states to explore from.
  uint frontier_states_count;                               // Size: 1. The number of states in frontier_states to explore from.
  uint explore_rounds_count;                                // Size: 1. The number of explore rounds achieved so far.
} explorer_scratchpad_t;


/******************************************************************************************************/
/******************************************************************************************************/
/* KERNEL	: Given a staring state and a completed abstraction/synthesis job, we explore the control   */
/*          graph starting from the initial given state up to a fixed-size horizon. The goal is to    */
/*          find as much (at least one if exists) control input from the original admissible controls */
/*          that is still can be applied to the initial state to reach the target and avoid the       */
/*          obstacles in the provided dynamic set. The target should be ideally in the reachable cone */
/*          leading to the original target. The obstacles can be any sets in the state space.         */
/******************************************************************************************************/
/******************************************************************************************************/
__kernel void explore_controls
(
  __global      xu_bags_t*	                 XU_bags,	                  //     IN: per-XU data for OARS and control flags
  __global      explorer_scratchpad_t*       explorer_scratchpad,       // IN/OUT: Explorer bag with frontier states and admissible control flags
  __constant    dynamic_sets_t*              explorer_config,           //     IN: Explorer communication bag with counters and flags
  __global      uint*                        found_admissible_control   //    OUT: Flag indicating if at least one admissible control has been found
) {

  const uint u_flat = UNIVERSAL_INDEX_Y;

  // Gate-keeping
  if (u_flat >= PROCESS_WIDTH_Y)
    return;

  // for each frontier state i could explore
  const int explore_idx_start = explorer_scratchpad->frontier_states_start + UNIVERSAL_INDEX_X;
  const int explore_idx_end = explorer_scratchpad->frontier_states_start + explorer_scratchpad->frontier_states_count;

  for (int i = explore_idx_start;  i < explore_idx_end;  i += GLOBAL_WIDTH_X) 
  {
    // load the state to explore from
    const uint x_flat = explorer_scratchpad->frontier_states[i];

    // Check if (x,u) is admissible from the original control law in memory, and if not, skip
    if(!is_u_admissible(XU_bags, x_flat, u_flat)) {
      continue;
    }

    // Convert flat state/input to concrete values
    const concrete_t sseta[ssDim] = { @@SS_ETA@@ };
    const concrete_t sslb[ssDim]  = { @@SS_LB@@ };
    const concrete_t ssub[ssDim]  = { @@SS_UB@@ };
    const concrete_t iseta[isDim] = { @@IS_ETA@@ };
    const concrete_t islb[isDim]  = { @@IS_LB@@ };
    const concrete_t isub[isDim]  = { @@IS_UB@@ };
    concrete_t x_conc[ssDim];
    concrete_t u_conc[isDim];  
    flat_to_concrete_ss(&x_flat, sslb, ssub, sseta, x_conc);
    flat_to_concrete_is(&u_flat, islb, isub, iseta, u_conc);

    // Simulate dynamics to get next state x_next
    concrete_t x_next_conc[ssDim];
#ifdef USE_ODE_SOLVER_POST
    rk4OdeSolver(x_next_conc, x_conc, u_conc, 'x');
#else
    post_dynamics(x_next_conc, x_conc, u_conc);
#endif	

    // If it lands in "dynamic" avoid, skip this input; next_x cannot be next frontier and u is no longer admissible
    if(is_x_in_any_set(x_next_conc, explorer_config->avoid_sets, explorer_config->num_avoid_sets)){
      continue;
    }

    // If it lands into "dynamic" target or this is last explore round, mark control as admissible
    if(is_x_in_any_set(x_next_conc, explorer_config->target_sets, explorer_config->num_target_sets) || explorer_scratchpad->explore_rounds_count == 1) {

      // Use the carried-over original input as admissible control
      const uint u_original_idx = explorer_scratchpad->frontier_states_carryover_inputs[i];
      atomic_or(&(explorer_scratchpad->new_admissible_controls[u_original_idx]), 1);
      atomic_or(found_admissible_control, 1);

    } else { // if not, then this is just a new frontier state to be explored later

      // Convert next concrete state (x_next_conc) to flat and store it in x_next_flat
      const symbolic_t ss_steps[ssDim] = { @@SS_STEPS@@ };
      uint x_next_flat = 0;
      for (int d = 0; d< ssDim; ++d) {
        /* quantize and symbolize */
        int sym = floor((x_next_conc[d]-sslb[d]+sseta[d]/2.0f)/sseta[d]);

        /* calculate targeted ss volume */
        int volume = 1;
        for (int j = 0; j<d; j++) {
          volume *= ss_steps[j];
        }

        // Accumulate into flat index
        x_next_flat += sym * volume;
      }
      
      // Make sure no duplicate frontier states are added.
      const uint old_visited_flag = atomic_xchg(&explorer_scratchpad->states_visited_flags[x_next_flat], 1);
      if(old_visited_flag == 0) {
        // add to frontier_states (atomically get index)
        const uint new_frontier_index = atomic_inc(explorer_scratchpad->new_frontier_counter);
        const uint index = explorer_scratchpad->frontier_states_start + explorer_scratchpad->frontier_states_count + new_frontier_index;

        // store the new frontier state
        explorer_scratchpad->frontier_states[index] = x_next_flat;

        // If we are in the first exploration round and we are investigating the root state, out-going inputs are used as original inputs
        // Otherwise, we carry over the original inputs with the found frontier states
        if(i == 0) {
          explorer_scratchpad->frontier_states_carryover_inputs[index] = u_flat;
        } else {
          explorer_scratchpad->frontier_states_carryover_inputs[index] = explorer_scratchpad->frontier_states_carryover_inputs[i];
        }
      }

    }
  }
}

/******************************************************************************************************/
/******************************************************************************************************/
/* KERNEL	: After the explore_controls kernel, we need to update the new number of frontier states    */
/*          and the start index of the new frontier states.                                           */
/******************************************************************************************************/
/******************************************************************************************************/
__kernel void explore_controls_post_update
(
  __global      explorer_scratchpad_t*    explorer_scratchpad       // IN/OUT: Explorer bag to be updated
){
  // only one work-item does the update
  if(UNIVERSAL_INDEX_X == 0) {
    explorer_scratchpad->frontier_states_start += explorer_scratchpad->frontier_states_count;
    explorer_scratchpad->frontier_states_count = explorer_scratchpad->new_frontier_counter[0];
    explorer_scratchpad->new_frontier_counter[0] = 0;
    explorer_scratchpad->explore_rounds_count -= 1;
  }
}

/******************************************************************************************************/
/******************************************************************************************************/
/* KERNEL	: Before the explore_controls kernel, we need to initialize the scratchpad.                 */
/******************************************************************************************************/
/******************************************************************************************************/
__kernel void explore_controls_init
(
  __global      explorer_scratchpad_t*    explorer_scratchpad       // IN/OUT: Explorer bag to be updated
){

  // Stuff that could be initialized over |X|-domain.
  for (int i = UNIVERSAL_INDEX_X;  i < PROCESS_WIDTH_X;  i += GLOBAL_WIDTH_X) {
    explorer_scratchpad->states_visited_flags[i] = 0;
  }

  // Stuff that could be initialized over |Y|-domain. Note: still number of global threads is GLOBAL_WIDTH_X.
  for (int i = UNIVERSAL_INDEX_X;  i < PROCESS_WIDTH_Y;  i += GLOBAL_WIDTH_X) {
    explorer_scratchpad->new_admissible_controls[i] = 0;
  }  

  // singletons
  if(UNIVERSAL_INDEX_X == 0) {
    // explorer_scratchpad->frontier_states[0] is already set by the host-side.
    // input to frontier_states[0] does not matter but we set it to 0
    explorer_scratchpad->frontier_states_carryover_inputs[0] = 0;
    explorer_scratchpad->new_frontier_counter[0] = 0;
    explorer_scratchpad->frontier_states_start = 0;
    explorer_scratchpad->frontier_states_count = 1;
    explorer_scratchpad->explore_rounds_count = (@@EXPLORE_CONTROLS_HORIZON@@);
  }

  // Simulate initial state and start from next one?
  if(UNIVERSAL_INDEX_X == 0) {
    if(explorer_scratchpad->simulate_initial_state != 0){
      const concrete_t sseta[ssDim] = { @@SS_ETA@@ };
      const concrete_t sslb[ssDim]  = { @@SS_LB@@ };
      const concrete_t ssub[ssDim]  = { @@SS_UB@@ };
      const concrete_t iseta[isDim] = { @@IS_ETA@@ };
      const concrete_t islb[isDim]  = { @@IS_LB@@ };
      const concrete_t isub[isDim]  = { @@IS_UB@@ };
      concrete_t x_conc[ssDim];
      concrete_t u_conc[isDim];  

      const uint x_flat = explorer_scratchpad->frontier_states[0];
      const uint u_flat = explorer_scratchpad->initial_control;
      flat_to_concrete_ss(&x_flat, sslb, ssub, sseta, x_conc);
      flat_to_concrete_is(&u_flat, islb, isub, iseta, u_conc);

      // Simulate dynamics to get next state x_next
      concrete_t x_next_conc[ssDim];
#ifdef USE_ODE_SOLVER_POST
      rk4OdeSolver(x_next_conc, x_conc, u_conc, 'x');
#else
      post_dynamics(x_next_conc, x_conc, u_conc);
#endif

      // Convert next concrete state (x_next_conc) to flat and store it in x_next_flat
      const symbolic_t ss_steps[ssDim] = { @@SS_STEPS@@ };
      uint x_next_flat = 0;
      for (int d = 0; d< ssDim; ++d) {
        /* quantize and symbolize */
        int sym = floor((x_next_conc[d]-sslb[d]+sseta[d]/2.0f)/sseta[d]);

        /* calculate targeted ss volume */
        int volume = 1;
        for (int j = 0; j<d; j++) {
          volume *= ss_steps[j];
        }

        // Accumulate into flat index
        x_next_flat += sym * volume;
      }

      // Place it back as initial frontier state
      explorer_scratchpad->frontier_states[0] = x_next_flat;
    }
  }
}