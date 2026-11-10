/************************************************************************************************/
/************************************************************************************************/
/* KERNEL-Function: SYNTHESIZE			parallel algorithm in (X)                 							    */
/************************************************************************************************/
/************************************************************************************************/
__kernel void synthesize(
	__global xu_bags_t*			XU_bags_process, 	// XU Data Main Buffer pointer shared among all devices in the process - Will be available for READ ONLY
	__global xu_bags_t*			XU_bags_local, 		// XU Data Sub-Buffer pointer, a window inside th main buffer - Will be available for READ and WRITE
	__constant ro_bag_t*		RO_bag				    // A read-only shared data bag
) {

	/* my global X Id */
	const symbolic_t universal_idx_x = UNIVERSAL_INDEX_X;
  const symbolic_t x_thread_idx = (0-GLOBAL_OFFSET_Y) + (universal_idx_x-GLOBAL_OFFSET_X)*PROCESS_WIDTH_Y;

	/* ABSTRACTION INFO :: WILL BE REPLACED IN FILE */
	const concrete_t sseta[ssDim] = { @@SS_ETA@@ };
	const concrete_t sslb[ssDim]  = { @@SS_LB@@ };
	const concrete_t ssub[ssDim]  = { @@SS_UB@@ };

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
	concrete_t  u_conc[isDim];
#endif

	/* variables to the previously computed hyper cube for growth bound */
	concrete_t cnc_dest_states_lb[ssDim];
	concrete_t cnc_dest_states_ub[ssDim];

	/* variables used for discrete abstraction */
	symbolic_t sym_lb[ssDim];
	symbolic_t sym_ub[ssDim];
	symbolic_t dim_posts_count[ssDim];
	symbolic_t posts_count;	
	symbolic_t postcell[ssDim];
	flat_t first_cell_in_dim[ssDim][FLAT_TYPE_SIZE];
	flat_t post[FLAT_TYPE_SIZE];			

	/* variables for flags */
	char x_flags;
	bool is_any_xu_changed_in_Z = false;							/* are any of our (x,u) changed in Z from last time ? we use this as check for the FP */
	char post_x_flags;
	char xu_flags;
	bool all_posts_in_Z;
	
	// is there one u that makes (x,u) outside ? [recheck]
	bool is_there_one_u = false;
	
	/* memory indices to access several locations */	
	symbolic_t xu_thread_idx, post_thread_idx;

	/* some temp variables */
	flat_t tmp_flat[FLAT_TYPE_SIZE];
	symbolic_t tmp_sym;

	/* read my x_flags */
	x_flags = XU_bags_local[x_thread_idx].flags;

	// Read the first_cell_in_dim from RO_bag
	for (unsigned int i = 0; i < ssDim; i++) {
    for (unsigned int j = 0; j < FLAT_TYPE_SIZE; j++) {
      first_cell_in_dim[i][j] = RO_bag->first_cell_in_dim[i][j];
    }
	}

#ifdef MEMORY_EFFICIENT
	for(unsigned int i=0; i<FLAT_TYPE_SIZE; i++) {
		grid_base_x[i] = ((__constant ro_bag_t*)RO_bag)[0].grid_base_x[i];
		grid_base_u[i] = ((__constant ro_bag_t*)RO_bag)[0].grid_base_u[i];
	}
#endif
	
	/* looping over all Us in the set (x,:) */
	for(unsigned long u=0; u < PROCESS_WIDTH_Y; u++) {

		/* compute memory thread index for current (x,u)*/
		xu_thread_idx = (u-GLOBAL_OFFSET_Y) + (universal_idx_x-GLOBAL_OFFSET_X)*PROCESS_WIDTH_Y;
		
		/* reading our xu_flags */
		xu_flags = XU_bags_local[xu_thread_idx].flags;/* MODIFIED + CORRECTED TO NEW MEMORY LAYOUT WITH SUB-BUFFERS*/ 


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

		/* for each post-state: check piZ */
		all_posts_in_Z = true;

#ifdef MEMORY_EFFICIENT
		/* reading and updating the flat=domain base as given by the manager code */
		flat_assign_singleton_symbolic(x_flat, &universal_idx_x);
		flat_assign_singleton_symbolic(u_flat, &u);
		flat_add(x_flat, x_flat, grid_base_x);
		flat_add(u_flat, u_flat, grid_base_u);

		/* converting my flat indices to concrete-valued n-dim values*/
		flat_to_concrete_ss(x_flat, sslb, ssub, sseta, x);
		flat_to_concrete_is(u_flat, islb, isub, iseta, u_conc);

		/* in case we use an ODE solver. if not, we just call the post function */
		#ifdef USE_ODE_SOLVER_POST
		rk4OdeSolver(xx, x, u_conc, 'x');
		#else
		post_dynamics(xx, x, u_conc);
		#endif	

		/* initializing the radius starting values for the growth bound computation*/
		for (unsigned int i = 0; i<ssDim; i++) {
			r[i] = sseta[i] / 2.0f + sserr[i];
    }

		/* in case we use an ODE solver. if not, we just call the radius function */
		#ifdef USE_ODE_SOLVER_RADIUS
		rk4OdeSolver(rr, r, u_conc, 'r');
		#else
		radius_dynamics(rr, r, u_conc);
		#endif

    /* in case the user provided a post-OARS-calc call-back */
#ifdef HAS_AFTER_OARS_CALLBACK
	  post_ODE(xx, rr, x, r, u_conc);
#endif

		/* computing the actual hyper-cube got from the growth bound computation */
		for (unsigned int i = 0; i<ssDim; i++) {
			cnc_dest_states_lb[i] = xx[i] - rr[i] - sserr[i];
			cnc_dest_states_ub[i] = xx[i] + rr[i] + sserr[i];
		}
#endif

		/* symbolizing the post hyper-rectangle*/
		posts_count = 1;		
		for (unsigned int i = 0; i<ssDim; i++) {

#ifndef MEMORY_EFFICIENT
			/* read the hyper cube*/
			cnc_dest_states_lb[i] = XU_bags_local[xu_thread_idx].cnc_dest_states_lb[i];
			cnc_dest_states_ub[i] = XU_bags_local[xu_thread_idx].cnc_dest_states_ub[i];
#endif
			/* is out of domain ? */
			if (cnc_dest_states_lb[i] < sslb[i] || cnc_dest_states_lb[i] > ssub[i] || cnc_dest_states_ub[i] < sslb[i] || cnc_dest_states_ub[i] > ssub[i]) {
				all_posts_in_Z = false;
				posts_count = 0;
				break;
			}

			/* quantize and symbolize */
			sym_lb[i] = floor((cnc_dest_states_lb[i]-sslb[i]+sseta[i]/2.0f)/sseta[i]);
			sym_ub[i] = floor((cnc_dest_states_ub[i]-sslb[i]+sseta[i]/2.0f)/sseta[i]);

			/* compute width per dimension */
			dim_posts_count[i] = sym_ub[i]-sym_lb[i]+1;

			/* update number of posts */
			posts_count *= dim_posts_count[i];
			postcell[i]=0;			
		}
	
		/* give the user a warning if we exceed number of posts expected : an increase beyond max makes the kernel slower
		users then may need to use a shorter sampling time or different quantization parameters */
		if (posts_count > MAX_POSTS_COUNT) {
			printf("\nWarning: one (x,u) has number of posts (=%lu) that exceeds recommended MAX_POSTS_COUNT! Please consider reducing the sampling period or increase the limit !\n", posts_count);
		}

		for(unsigned int k=0; k<posts_count; k++) {

			/* compute the symbolic index of the post from its flat index */
			flat_assign_zero(post);
			for(int i=0; i<ssDim; i++) {
				symbolic_t tmp_sym = sym_lb[i]+postcell[i];
				flat_assign_singleton_symbolic(tmp_flat, &tmp_sym);
				flat_mul(tmp_flat, tmp_flat, first_cell_in_dim[i]);
				flat_add(post, post, tmp_flat);
			}

			postcell[0]++;
			for(int i=0; i<ssDim-1; i++) {
				if(postcell[i]==dim_posts_count[i]) {
					postcell[i]=0;
					postcell[i+1]++;
				}
			}					


			/* now we have the post lets get data from (post,u=0) */
			/* if out-of-process-domain, skip */
			/* in non-MPI: this need to be skipped since PROCESS=UNIVERSAL*/
			if(post[0] > UNIVERSAL_WIDTH_X-1) {
				continue;
			}

		
			/* TODO: is this sufficient for large global space ? you have to divide it and do many enqueues */			
			singleton_symbolic_assign_flat(&tmp_sym,post);
			post_thread_idx = 0 + (tmp_sym-PROCESS_OFFSET_X)*PROCESS_WIDTH_Y;


// if we are using MPI, the post info might belong to another process
// we check this case and if so, we load read the info form the req_resp masks
// -----------------------------------------------------------------------------------------------
#ifdef PFACES_USE_MPI //									M P I
// -----------------------------------------------------------------------------------------------
			// if it is out of our global domain but not exceeding the UNIVERSAL_X_RANGE 
			// => it lies within another neighboring MPI process !
			if(
			  ((post[0] > (GLOBAL_OFFSET_X+PROCESS_WIDTH_X-1)) || (post[0] < GLOBAL_OFFSET_X)) &&
			  (!((post[0] > (UNIVERSAL_OFFSET_X+UNIVERSAL_WIDTH_X-1)) || (post[0] < UNIVERSAL_OFFSET_X)))
			  ) {
					// Now we should get the data set by the MPI in the masks
					symbolic_t myUIntIndex = (symbolic_t)(k/(sizeof(uint) * 8));
					uint myBitMask = 1 << (k%(sizeof(uint) * 8));		
					
					// if not flagged, it is bad !
					if(!(my_posts_req_resp[myUIntIndex] & myBitMask)) {
						all_posts_in_Z = false;
						break;
					}
			} else { 
				// Now we are in our local are and we should get the data from our memory as usual
				post_x_flags = XU_bags_process[post_thread_idx].flags;
				if(post_x_flags & 0x04) { /* for 0b00000100*/
					all_posts_in_Z = false;					
					break;
				}
				if(x_flags & 0x08) { /* for 0b00001000*/
					// use: is_PiZ+
					if(!(post_x_flags & 0x40)) { /* for 0b01000000 */
						all_posts_in_Z = false;
						break;
					}
				} else {
					// use: is_PiZ-
					if(!(post_x_flags & 0x10)) { /* for 0b00010000*/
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
			if(post_x_flags & 0x04) { /* for 0b00000100*/
				all_posts_in_Z = false;
				break;
			}

			/* now we check the is_Pi flag to know whether this post state of has any (x,:) in the Z set */
			/* the sign +/- is used to alternate between sequential execution of the kernel */
			if(x_flags & 0x08) { /*for 0b00001000*/
				// use: is_PiZ+
				if(!(post_x_flags & 0x40)) { /* for 0b01000000*/
					all_posts_in_Z = false;
					break;
				}

			} else { 				
				// use: is_PiZ-
				if(!(post_x_flags & 0x10)) { /*for 0b00010000*/
					all_posts_in_Z = false;
					break;
				}

			}
#endif			
		}

		/* now we are done with all posts ! we collect and save data */
		/* are all of them in Z ? we need to declare that isPiZ need to be set in local x_flags */
		if(all_posts_in_Z) {
			is_there_one_u = true;
		}

		/* is it a reachability problem ?
		Consider control actions only when they appear in the first time by looking to the last FP */
#ifdef HAS_TARGET		
		/* is isPiZ changed (i.e., is last FP witnessed X entering (for the first time) to Z for some Us) ? = first time to enter the Z */
		if (	  /* for 0b00001000*/  /* for 0b01000000*/  /* for 0b00010000*/
			( (x_flags & 0x08) &&  (x_flags & 0x40) && !(x_flags & 0x10)) ||	/*mode +, is_PiZ+ = 1 and is_PiZ- = 0*/
			(!(x_flags & 0x08) && !(x_flags & 0x40) &&  (x_flags & 0x10))		/*mode -, is_PiZ+ = 0 and is_PiZ- = 1*/
			) {
			/* is mu U was one of those causing X to enter in Z ? = (i entered Z last time but not the one before it)*/
			if (xu_flags & 0x80) { /*for 0b10000000*/
				xu_flags |= 0x01; /*for 0b00000001*/
      }
		}
#endif


		/* shifting older isZ one to is(k-1) and store new one in isZ(k) */
		if(xu_flags & 0x80) { /*for 0b10000000*/
			xu_flags |= 0x20; /*for 0b00100000*/
    } else {
			xu_flags &= 0xDF; /*for 0b11011111*/
    }

		/* set me as a member of the nex Z or not */
		if(all_posts_in_Z) {
			xu_flags |= 0x80; /*for 0b10000000*/
    } else {
			xu_flags &= 0x7F; /*for 0b01111111*/
    }


		// it is not avoid and has the membership in Z changed for this (x,u)?
		// then we need to declare this to be set later in the x_flags
		if (((xu_flags << 2)&0x80) ^ (xu_flags & 0x80)) {
			if (!(xu_flags & 0x04)) { /*for 0b00000100*/
				is_any_xu_changed_in_Z = true;
			}				
		}

		/* update if not in avoid
		   if it is in avoid, it stays as it is and no changes happen to it
		   regarding the shifting and setting new ! */
		if(!(xu_flags & 0x04)) { /*for 0b00000100*/
			XU_bags_local[xu_thread_idx].flags = xu_flags;
    }

		/* if this is u=0, update the x_flags so that it gets latest version
		   note this does not change the +/- */
		if(u == 0) { 
			x_flags = xu_flags;
		}
	}

	/*	|is_Z(k)|is_PiZ+|is_Z(k-1)|is_PiZ-|+-|isX_A|isX_S|isX_T|*/
	if(x_flags & 0x08) { /*for 0b00001000*/
		/*we are in +. we use - */
		if(is_there_one_u){
			x_flags |= 0x10; /*for 0b00010000*/	/* set isPi- = 1*/
			x_flags &= 0xF7; /*for 0b11110111*/	/* set -*/
		} else { 
			x_flags &= 0xEF; /*for 0b11101111*/	/* set isPi- = 0*/
			x_flags &= 0xF7; /*for 0b11110111*/	/* set -*/
		}		
	}else{ 
		/*we are in -. we use + */
		if(is_there_one_u) { 
			x_flags |= 0x40; /*for 0b01000000*/	/* set isPi+ = 1*/
			x_flags |= 0x08; /*for 0b00001000*/	/* set +*/
		} else { 
			x_flags &= 0xBF; /*for 0b10111111*/	/* set isPi+ = 0*/
			x_flags |= 0x08; /*for 0b00001000*/	/* set +*/
		}
	}


	if(is_any_xu_changed_in_Z) { 
#ifdef HAS_TARGET
		// this kernel now uses reachability and the safe_bit is unused
		// we use this bit for the FP check result for all (current x, u)
		x_flags |= 0x02; /*for 0b00000010*/
#endif	
#ifdef HAS_SAFE
		// this kernel now uses safety and the target_bit is unused
		// we use this bit for the FP check result for all (current x, u)
		x_flags |= 0x01; /*for 0b00000001*/
#endif
	} else { 
#ifdef HAS_TARGET
		// this kernel now uses reachability and the safe_bit is unused
		// we use this bit for the FP check result for all (current x, u)
		x_flags &= 0xFD; /*for 0b11111101*/
#endif	
#ifdef HAS_SAFE
		// this kernel now uses safety and the target_bit is unused
		// we use this bit for the FP check result for all (current x, u)
		x_flags &= 0xFE; /*for 0b11111110*/
#endif
	}

	/* writing the x-flags to the memory bag */
	XU_bags_local[x_thread_idx].flags = x_flags;
}