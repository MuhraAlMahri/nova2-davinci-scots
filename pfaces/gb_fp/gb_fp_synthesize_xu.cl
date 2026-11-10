/************************************************************************************************/
/************************************************************************************************/
/* KERNEL-Function: SYNTHESIZE			parallel algorithm in (X,U)							    */
/************************************************************************************************/
/************************************************************************************************/
__kernel void synthesize(
	__global xu_bags_t*			XU_bags_process, 	// XU Data Main Buffer pointer shared among all devices in the process - Will be available for READ ONLY
	__global xu_bags_t*			XU_bags_local, 		// XU Data Sub-Buffer pointer, a window inside th main buffer - Will be available for READ and WRITE
	__constant ro_bag_t*		RO_bag				// A read-only shared data bag
) {

	// local variables : must be INT (32bits) as atomics is defined for 32 bits only
  //        bits  7-0: has the template as the flags in the bag
  //        bits 15-8: (is_any_xu_changed_in_Z|-|-|-|-|-|-|at_least_one_xu_in_Z)
	__local	  uint x_flags[SYNTHESIZE_WORKGROUP_SIZE_X];

	// Constants
	const concrete_t sseta[ssDim] = { @@SS_ETA@@ };
	const concrete_t sslb[ssDim]  = { @@SS_LB@@ };
	const concrete_t ssub[ssDim]  = { @@SS_UB@@ };
	const symbolic_t universal_idx_x = UNIVERSAL_INDEX_X;
	const symbolic_t universal_idx_u = UNIVERSAL_INDEX_Y;
	const symbolic_t local_idx_x = get_local_id(X_DIM);
	const symbolic_t local_idx_u = get_local_id(Y_DIM);
  const symbolic_t x_thread_idx = (0 - GLOBAL_OFFSET_Y) + (universal_idx_x - GLOBAL_OFFSET_X)*PROCESS_WIDTH_Y;
  const symbolic_t xu_thread_idx = (universal_idx_u - GLOBAL_OFFSET_Y) + (universal_idx_x - GLOBAL_OFFSET_X)*PROCESS_WIDTH_Y;

#ifdef MEMORY_EFFICIENT
	const concrete_t sserr[ssDim] = { @@SS_ERR@@ };	
	const concrete_t iseta[isDim] = { @@IS_ETA@@ };
	const concrete_t islb[isDim]  = { @@IS_LB@@ };
	const concrete_t isub[isDim]  = { @@IS_UB@@ };
	const concrete_t iserr[isDim] = { @@IS_ERR@@ };
	flat_t	 grid_base_x[FLAT_TYPE_SIZE];
	flat_t	 grid_base_u[FLAT_TYPE_SIZE];
	flat_t	 x_flat[FLAT_TYPE_SIZE];
	flat_t	 u_flat[FLAT_TYPE_SIZE];
	concrete_t xx[ssDim];
	concrete_t rr[ssDim];
	concrete_t  r[ssDim];
	concrete_t  x[ssDim];
	concrete_t  u[isDim];
#endif

	// variables to the previously computed hyper cube for growth bound
	concrete_t cnc_dest_states_lb[ssDim];
	concrete_t cnc_dest_states_ub[ssDim];

	// Variables used for discrete abstraction
	symbolic_t sym_lb[ssDim];
	symbolic_t sym_ub[ssDim];
	symbolic_t dim_posts_count[ssDim];
	symbolic_t posts_count = 1;
	symbolic_t postcell[ssDim];
	flat_t first_cell_in_dim[ssDim][FLAT_TYPE_SIZE];
	flat_t post[FLAT_TYPE_SIZE];

	// memory indices to access several locations
	symbolic_t post_thread_idx;

	// Variables to manage different flags
	char post_x_flags;
	char xu_flags;
	uint my_private_xu_behav_flags = 0x00;
	bool all_posts_in_Z = true;

	// some temp variables
	flat_t tmp_flat[FLAT_TYPE_SIZE];
	symbolic_t tmp_sym;
	uint temp_32bits;

	// Set our (x,u)_flags to indicate whether we still in Z or not
	xu_flags = XU_bags_local[xu_thread_idx].flags;

	// Am i the first (x,u)_item in the column (a.k.a. one of group leaders)? read the x_flag to
  // local memory to be used by my colleagues in the column !
	if (local_idx_u == 0) {
		x_flags[local_idx_x] = 0;
		x_flags[local_idx_x] |= XU_bags_local[x_thread_idx].flags;
		x_flags[local_idx_x] &= 0x000000FF;
	}

// If using MPI, load the post-req-resp masks to be used during synthesis
// -----------------------------------------------------------------------------------------------
#ifdef PFACES_USE_MPI //							M P I	
// -----------------------------------------------------------------------------------------------
		uint my_posts_req_resp[MAX_POSTS_COUNT/(sizeof(uint) * 8)];

		// initiate a zero-valued copy of the bit mask	
		for(unsigned int k=0; k<MAX_POSTS_COUNT/(sizeof(uint) * 8); k++) {
			my_posts_req_resp[k] = XU_bags_local[xu_thread_idx].posts_req_resp[k];	
    }
// -----------------------------------------------------------------------------------------------
#endif	//											M P I
// -----------------------------------------------------------------------------------------------

	// Read the first_cell_in_dim from RO_bag
	for (unsigned int i = 0; i < ssDim; i++) {
    for (unsigned int j = 0; j < FLAT_TYPE_SIZE; j++) {
      first_cell_in_dim[i][j] = RO_bag->first_cell_in_dim[i][j];
    }
	}

// If using mem-efficient-mode, we need to calculate the OARS
#ifdef MEMORY_EFFICIENT
	// Read flat=domain base as given by the manager code
	for(unsigned int i=0; i<FLAT_TYPE_SIZE; i++){
		grid_base_x[i] = ((__constant ro_bag_t*)RO_bag)[0].grid_base_x[i];
		grid_base_u[i] = ((__constant ro_bag_t*)RO_bag)[0].grid_base_u[i];
	}
	flat_assign_singleton_symbolic(x_flat, &universal_idx_x);
	flat_assign_singleton_symbolic(u_flat, &universal_idx_u);
	flat_add(x_flat, x_flat, grid_base_x);
	flat_add(u_flat, u_flat, grid_base_u);

	// Convert flat indices to concrete-valued n-dim values
	flat_to_concrete_ss(x_flat, sslb, ssub, sseta, x);
	flat_to_concrete_is(u_flat, islb, isub, iseta, u);

	// Calculate post state using post-map or ODE solver
#ifdef USE_ODE_SOLVER_POST
	rk4OdeSolver(xx, x, u, 'x');
#else
	post_dynamics(xx, x, u);
#endif	

	// Initialize the radius starting values
	for (unsigned int i = 0; i<ssDim; i++)
		r[i] = sseta[i] / 2.0 + sserr[i];

	// Calculate post radius using a post-map or ODE solver
#ifdef USE_ODE_SOLVER_RADIUS
	rk4OdeSolver(rr, r, u, 'r');
#else
	radius_dynamics(rr, r, u);
#endif

  // Call the user provided post-OARS-calc call-back function
#ifdef HAS_AFTER_OARS_CALLBACK
	post_ODE(xx, rr, x, r, u);
#endif
	
	// Compute the hyper-rectangle representing the OARS
	for (unsigned int i = 0; i<ssDim; i++) {
		cnc_dest_states_lb[i] = xx[i] - rr[i] - sserr[i];
		cnc_dest_states_ub[i] = xx[i] + rr[i] + sserr[i];
	}
#endif

	// Quantize/symbolize the OARS to calculate the number of post elements and their count in each dimension
	for (unsigned int i = 0; i < ssDim; i++) {

#ifndef MEMORY_EFFICIENT
    // read the OARS in case non-mem-efficient version is used
		cnc_dest_states_lb[i] = XU_bags_local[xu_thread_idx].cnc_dest_states_lb[i];
		cnc_dest_states_ub[i] = XU_bags_local[xu_thread_idx].cnc_dest_states_ub[i];
#endif

		// Out-of-domain check: if any part of the OARS is out of domain, we consider the current item 
    // out from any further calculations
		if (cnc_dest_states_lb[i] < sslb[i] || cnc_dest_states_lb[i] > ssub[i] || cnc_dest_states_ub[i] < sslb[i] || cnc_dest_states_ub[i] > ssub[i]) { 
			all_posts_in_Z = false; 
			posts_count = 0; 
			break; 
		}
		
		// Quantize and symbolize
		sym_lb[i] = floor((cnc_dest_states_lb[i] - sslb[i] + sseta[i] / 2.0f) / sseta[i]);
		sym_ub[i] = floor((cnc_dest_states_ub[i] - sslb[i] + sseta[i] / 2.0f) / sseta[i]);

		// Calculate widths per dimension
		dim_posts_count[i] = sym_ub[i] - sym_lb[i] + 1;
		
		// Update number of posts elements
		posts_count *= dim_posts_count[i];

    // Initialize cell counter for later use
		postcell[i] = 0;
	}

	// Give a warning if we exceed number of posts expected: an increase beyond max makes the kernel slower users
  // then may need to use a shorter sampling time or different quantization parameters.
	if (posts_count > MAX_POSTS_COUNT) {
		printf("\nWarning: one (x,u) has number of posts (=%lu) that exceeds recommended MAX_POSTS_COUNT! Please consider reducing the sampling period or increase the limit !\n", posts_count);
	}

	// -----------------------------------------------------------------------------------------------
  // Sync work-group items: we need to make sure all items have data read in x_flags before collaborative work
  // -----------------------------------------------------------------------------------------------
	barrier(CLK_LOCAL_MEM_FENCE);
  // -----------------------------------------------------------------------------------------------

	// Loop over all post states
	for (unsigned int k = 0; k < posts_count; k++) {

		// Compute the flat index of the post (x-flat)
		flat_assign_zero(post);
		for (int i = 0; i < ssDim; i++) {
			tmp_sym = sym_lb[i] + postcell[i];
			flat_assign_singleton_symbolic(tmp_flat, &tmp_sym);
			flat_mul(tmp_flat, tmp_flat, first_cell_in_dim[i]);
			flat_add(post, post, tmp_flat);
		}

    // Increment the post_cell counter
		postcell[0]++;
		for (int i = 0; i < ssDim - 1; i++) {
			if (postcell[i] == dim_posts_count[i]) {
				postcell[i] = 0;
				postcell[i + 1]++;
			}
		}

		// if for any reason out-of-universal-domain, skip
		if (post[0] > UNIVERSAL_WIDTH_X - 1) {
			continue;
		}

		// Calculate the xu-flat with (u = 0)
		singleton_symbolic_assign_flat(&tmp_sym, post);
		post_thread_idx = 0 + (tmp_sym-PROCESS_OFFSET_X)* PROCESS_WIDTH_Y;

// if we are using MPI, the post info might belong to another process
// we check this case and if so, we load read the info form the req_resp masks
// -----------------------------------------------------------------------------------------------
#ifdef PFACES_USE_MPI //									M P I
// -----------------------------------------------------------------------------------------------
			// if it is out of our global domain but not exceeding the UNIVERSAL_X_RANGE 
			// => it lies within another neiboring MPI process !
			if(
			  ((post[0] > (GLOBAL_OFFSET_X+PROCESS_WIDTH_X-1)) || (post[0] < GLOBAL_OFFSET_X)) &&
			  (!((post[0] > (UNIVERSAL_OFFSET_X+UNIVERSAL_WIDTH_X-1)) || (post[0] < UNIVERSAL_OFFSET_X)))
			  ){ 
					// Now we should get the data set by the MPI in the masks
					symbolic_t myUIntIndex = (symbolic_t)(k/(sizeof(uint) * 8));
					uint myBitMask = 1 << (k%(sizeof(uint) * 8));		
					
					// if not flaged, it is bad !
					if(!(my_posts_req_resp[myUIntIndex] & myBitMask)){ 
						all_posts_in_Z = false;
						break;
					}
			}else{ 
				// Now we are in our local are and we should get the data from our memory as usual
				post_x_flags = XU_bags_process[post_thread_idx].flags;
				if(post_x_flags & 0x04){ /*for 0b00000100*/
					all_posts_in_Z = false;					
					break;
				}
				if(((char)x_flags[local_idx_x]) & 0x08){ /*for 0b00001000*/
					// use: is_PiZ+
					if(!(post_x_flags & 0x40)){ /*for 0b01000000*/
						all_posts_in_Z = false;
						break;
					}
				}else{ 				
					// use: is_PiZ-
					if(!(post_x_flags & 0x10)){ /*for 0b00010000*/
						all_posts_in_Z = false;
						break;
					}

				}				
			}
// -----------------------------------------------------------------------------------------------
#endif //													M P I
// -----------------------------------------------------------------------------------------------
#ifndef PFACES_USE_MPI
			/* read the flags from the leader for which this post state belongs the flags has the template */
			/*	|is_Z(k)|is_PiZ+|is_Z(k-1)|is_PiZ-|+-|isX_A|isX_S|isX_T| */
			/* we will be interested in the is_Pi flag ! */
			post_x_flags = XU_bags_process[post_thread_idx].flags;
	
			/* is the post an avoid ? : no need to continue with other posts  and this (x,u) will get out of Z. */
			if (post_x_flags & 0x04) { /*for 0b00000100*/
				all_posts_in_Z = false;
				break;
			}

			/* now we check the is_Pi flag to know whether this post state of has any (x,:) in the Z set */
			/* the sign +/- is used to alternate between sequential execution of the kernel */
			if (((char)x_flags[local_idx_x]) & 0x08) { /*for 0b00001000*/
				// use: is_PiZ+
				if (!(post_x_flags & 0x40)) { /*for 0b01000000*/
					all_posts_in_Z = false;
					break;
				}

			} else {
				// use: is_PiZ-
				if (!(post_x_flags & 0x10)) { /*for 0b00010000*/
					all_posts_in_Z = false;
					break;
				}

			}
#endif			
	}


	/* now we are done with all posts ! we collect and save data */
	/* are all of them in Z ? we need to declare that isPiZ need to be set in local x_flags */
	if (all_posts_in_Z) {
		my_private_xu_behav_flags |= 0x01; /*for 0b00000001*/
  }

	/* is it a reachability problem ?
	   Consider control actions only when they appear in the first time by looking to the last FP */
#ifdef HAS_TARGET		
	/* is isPiZ changed (i.e., is last FP witnessed X entering (for the first time) to Z for some Us) ? = first time to enter the Z */
	if (                            /*for 0b00001000*/                        /*for 0b01000000*/                        /*for 0b00010000*/
		( (((char)x_flags[local_idx_x]) & 0x08) &&  (((char)x_flags[local_idx_x]) & 0x40) && !(((char)x_flags[local_idx_x]) & 0x10)) ||	/*mode +, is_PiZ+ = 1 and is_PiZ- = 0*/
		(!(((char)x_flags[local_idx_x]) & 0x08) && !(((char)x_flags[local_idx_x]) & 0x40) &&  (((char)x_flags[local_idx_x]) & 0x10))		/*mode -, is_PiZ+ = 0 and is_PiZ- = 1*/
	   ) {
		/* is mu U was one of those causing X to enter in Z ? = (i entered Z last time but not the one before it)*/
		if (xu_flags & 0x80) { /*for 0b10000000*/
			xu_flags |= 0x01; /*for 0b00000001*/
    }
	}
#endif

	/* shifting older isZ one to is(k-1) and store new one in isZ(k) */
	if (xu_flags & 0x80) { /*for 0b10000000*/
		xu_flags |= 0x20; /*for 0b00100000*/
	} else {
		xu_flags &= 0xDF; /*for 0b11011111*/
  }

	/* set me as a member of the nex Z or not */
	if (all_posts_in_Z) {
		xu_flags |= 0x80; /*for 0b10000000*/
	} else {
		xu_flags &= 0x7F; /*for 0b01111111*/
  }

	/* it is not avoid and has the membership in Z changed for this (x,u)?
	   then we need to declare this to be set later in the x_flags */
	if (
		!((xu_flags << 2) & 0x80) &&	/* was not in Z */
		(xu_flags & 0x80) && 			/* now in Z*/
		!(xu_flags & 0x04)		/* not avoid*/ /*for 0b00000100*/
		) {
		my_private_xu_behav_flags |= 0x80; /*for 0b10000000*/
	} else {
		my_private_xu_behav_flags &= 0x7F; /*for 0b01111111*/
  }
 
	if (my_private_xu_behav_flags != 0) {
		temp_32bits = my_private_xu_behav_flags;
		temp_32bits <<= 8;
		temp_32bits &= 0x0000FF00;
		atomic_or(&x_flags[local_idx_x], temp_32bits);
	}

	// update if not in avoid
	// if it is in avoid, it stays as it is and no changes happen to it
	// regarding the shifting and setting new !
	if (!(xu_flags & 0x04)) { /*for 0b00000100*/
		XU_bags_local[xu_thread_idx].flags = xu_flags;
  }


	/**************************************************************************************************************************************************/
	barrier(CLK_LOCAL_MEM_FENCE);			// all work-group colleagues collect here ! make sure all U columns are done ! MY WATCH HAS ENDED !
	/**************************************************************************************************************************************************/

	/* now the group-leaders updates the x_flags*/
	if (local_idx_u == 0) {
		temp_32bits = x_flags[local_idx_x];
		temp_32bits >>= 8;
		temp_32bits &= 0x000000FF;
		my_private_xu_behav_flags = temp_32bits;

		/* is_PiZ+ or is_PiZ- ?*/
		if (xu_flags & 0x08) {	/*for 0b00001000*/
			/*we are in +. we use - */
			if (my_private_xu_behav_flags & 0x01) {
				xu_flags |= 0x10; /*for 0b00010000*/ /* set isPi- = 1*/
				xu_flags &= 0xF7; /*for 0b11110111*/ /* set -*/
			} else {
				xu_flags &= 0xEF; /*for 0b11101111*/ /* set isPi- = 0*/
				xu_flags &= 0xF7; /*for 0b11110111*/ /* set -*/
			}
		} else {
			/*we are in -. we use + */
			if (my_private_xu_behav_flags & 0x01) {
				xu_flags |= 0x40; /*for 0b01000000*/ /* set isPi+ = 1*/
				xu_flags |= 0x08; /*for 0b00001000*/ /* set +*/
			} else {
				xu_flags &= 0xBF; /*for 0b10111111*/ /* set isPi+ = 0*/
				xu_flags |= 0x08; /*for 0b00001000*/ /* set +*/
			}
		}


		if (my_private_xu_behav_flags & 0x80) {
#ifdef HAS_TARGET
			// this kernel now uses reachability and the safe_bit is unused
			// we use this bit for the FP check result for all (current x, u)
			xu_flags |= 0x02; /*for 0b00000010*/
#endif	
#ifdef HAS_SAFE
			// this kernel now uses safety and the target_bit is unused
			// we use this bit for the FP check result for all (current x, u)
			xu_flags |= 0x01; /*for 0b00000001*/
#endif
		} else {
#ifdef HAS_TARGET
			// this kernel now uses reachability and the safe_bit is unused
			// we use this bit for the FP check result for all (current x, u)
			xu_flags &= 0xFD; /*for 0b11111101*/
#endif	
#ifdef HAS_SAFE
			// this kernel now uses safety and the target_bit is unused
			// we use this bit for the FP check result for all (current x, u)
			xu_flags &= 0xFE; /*for 0b11111110*/
#endif
		}

		/* writing the x-flags by the group leader to the memory bag */
		XU_bags_local[x_thread_idx].flags = xu_flags;
	}
}
