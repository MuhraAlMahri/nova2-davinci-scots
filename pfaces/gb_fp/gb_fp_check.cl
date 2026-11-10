/************************************************************************************************/
/************************************************************************************************/
/* KERNELS	: CHECK   																		    */
/************************************************************************************************/
/************************************************************************************************/
__kernel void check(
	__global xu_bags_t*			XU_bags_process, 	// XU Data Main Buffer pointer shared among all devices in the process - Will be available for READ ONLY
	__global xu_bags_t*			XU_bags_local, 		// XU Data Sub-Buffer pointer, a window inside th main buffer - Will be available for READ and WRITE
	__constant ro_bag_t*		RO_bag,				    // A read-only shared data bag	
	__global int*			global_result
) {

	/* a local variable to collect results cooperatively with other colleagues */
	__local int	local_result[1];

	/* variables for flags and indices */
	const symbolic_t universal_idx_x = UNIVERSAL_INDEX_X;
	const symbolic_t x_thread_idx = (0 - GLOBAL_OFFSET_Y) + (universal_idx_x - GLOBAL_OFFSET_X)*PROCESS_WIDTH_Y;
  int x_flags_as_int = 0x00;

  /* read the flags for my current x */
	char x_flags = XU_bags_local[x_thread_idx].flags;
	
	/* initiate the local result */
	local_result[0] = 0x00;

	/**************************************************************************************************************************************************/
	barrier(CLK_LOCAL_MEM_FENCE);			// wait for init between all work-items in the group
	/**************************************************************************************************************************************************/

	/* is it a reachability problem ? */
#ifdef HAS_TARGET
	// this kernel now uses reachability and the safe_bit is unused
	// we use this bit for the FP check result for all (current x, u)
	x_flags_as_int = (int)(x_flags & 0x02); /*for 0b00000010*/
#endif	

	/* is it a safety problem ? */
#ifdef HAS_SAFE
	// this kernel now uses safety and the target_bit is unused
	// we use this bit for the FP check result for all (current x, u)
	x_flags_as_int = (int)(x_flags & 0x01); /*for 0b00000001*/
#endif

	/* update the local result atomically */
#ifdef PFACES_USE_MPI
	atomic_add(local_result, x_flags_as_int);
#else
	atomic_or(local_result, x_flags_as_int);
#endif

	/**************************************************************************************************************************************************/
	barrier(CLK_GLOBAL_MEM_FENCE);		// wait for check completion
	/**************************************************************************************************************************************************/

	/* am i the leader of my group ? write the collected results */
	if (get_local_id(0) == 0 && local_result[0] != 0x00) {
#ifdef PFACES_USE_MPI
		atomic_add(global_result, local_result[0]);
#else
		atomic_or(global_result, local_result[0]);
#endif
  }
}
