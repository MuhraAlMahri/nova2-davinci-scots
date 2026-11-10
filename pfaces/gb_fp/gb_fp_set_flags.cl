/******************************************************************************************************/
/******************************************************************************************************/
/* KERNEL	: Applies changes to the flags in the XU_bags based on dynamic data (target, safe, avoid).  */
/******************************************************************************************************/
/******************************************************************************************************/
__kernel void set_flags
(
	__global xu_bags_t*	 XU_bags_process, 	  // per-XU Data Main Buffer pointer shared among all devices in the process - Will be available for READ ONLY
	__global xu_bags_t*	 XU_bags_local,       // per-XU Data Sub-Buffer pointer, a window inside th main buffer - Will be available for READ and WRITE
  __constant dynamic_sets_t* dynamic_sets   // Read-only object with details about the dynamic sets
) {

	const concrete_t sseta[ssDim] = { @@SS_ETA@@ };
	const concrete_t sslb[ssDim]  = { @@SS_LB@@ };
	const concrete_t ssub[ssDim]  = { @@SS_UB@@ };
  const symbolic_t universal_idx_x = UNIVERSAL_INDEX_X;
  const symbolic_t universal_idx_u = UNIVERSAL_INDEX_Y;
  symbolic_t flat_thread_idx;
  flat_t x_flat[FLAT_TYPE_SIZE];
  concrete_t x[ssDim];

  flat_thread_idx = (universal_idx_u-GLOBAL_OFFSET_Y) + (universal_idx_x-GLOBAL_OFFSET_X)*PROCESS_WIDTH_Y;
  flat_assign_singleton_symbolic(x_flat, &universal_idx_x);
  flat_to_concrete_ss(x_flat, sslb, ssub, sseta, x);

	/* if this (x,u) has x to be avoided, set it as avoid 0x04 and finish */
	char x_in_avoid = is_x_in_any_set(x, dynamic_sets->avoid_sets, dynamic_sets->num_avoid_sets);
	if(x_in_avoid) {
		XU_bags_local[flat_thread_idx].flags = 0x04; /*was: 0b00000100*/
    return;
  }

  /* initial flags */
  char xu_flags = 0x00;
  bool x_is_safe_or_target = false;

  /* apply: note we are either solving a REACH or SAFE problem and hence only one of them */
#ifdef HAS_TARGET
  bool x_in_target = is_x_in_any_set(x, dynamic_sets->target_sets, dynamic_sets->num_target_sets);
	if(x_in_target) {
		xu_flags |= 0x81;
    x_is_safe_or_target = true;
  } else {
		xu_flags &= 0x7E;
  }
#endif
#ifdef HAS_SAFE
	bool x_in_safe = is_x_in_any_set(x, dynamic_sets->safe_sets, dynamic_sets->num_safe_sets);
	if(x_in_safe) {
		xu_flags |= 0x82;
    x_is_safe_or_target = true;
  } else {
		xu_flags &= 0x7D;
  }
#endif

	// am i the leader of the group (x,:) ?
	if(universal_idx_u == 0 && x_is_safe_or_target) {
    xu_flags |= 0x10;
	}
  
	/* put the initial flags to their position in the memory */
	XU_bags_local[flat_thread_idx].flags = xu_flags;
}
