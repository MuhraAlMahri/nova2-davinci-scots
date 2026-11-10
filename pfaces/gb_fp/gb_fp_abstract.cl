// Debug defines
// -----------
// How to use ?
// 1- Make sure your Eta for X and U is not less than 0.05f and uncomment the next lines and change concrete x (4d) and u (2d):
/*
#define DEBUG_X0 10.0f
#define DEBUG_X1 5.0f
#define DEBUG_X2 3.0f
#define DEBUG_X3 0.0f
#define DEBUG_U0 0.0f
#define DEBUG_U1 0.0f
#define DEBUG_XU x[0] < (DEBUG_X0+0.05f) && x[0] > (DEBUG_X0-0.05f) &&  x[1] < (DEBUG_X1+0.05f) && x[1] > (DEBUG_X1-0.05f) && x[2] < (DEBUG_X2+0.05f) && x[2] > (DEBUG_X2-0.05f) && x[3] < (DEBUG_X3+0.05f) && x[3] > (DEBUG_X3-0.05f) && u[0] < (DEBUG_U0+0.05f) && u[0] > (DEBUG_U0-0.05f) && u[1] < (DEBUG_U1+0.05f) && u[1] > (DEBUG_U1-0.05f)
*/
// 2- anywhere you need to inspect them (examples):
/*
	if(DEBUG_XU){
		printf("sseta: %f,%f,%f,%f\n",sseta[0],sseta[1],sseta[2],sseta[3]);
		printf("sslb: %f,%f,%f,%f\n",sslb[0],sslb[1],sslb[2],sslb[3]);
		printf("ssub: %f,%f,%f,%f\n",ssub[0],ssub[1],ssub[2],ssub[3]);
		printf("flat_thread_idx=%d\n",flat_thread_idx);
		printf("global_x,global_y=%d,%d\n",universal_idx_x, universal_idx_u);
		printf("x_flat,u_flat=%d,%d\n",x_flat[0],u_flat[0]);
		printf(" ==> %f,%f,%f,%f --(%f,%f)->\n",x[0],x[1],x[2],x[3],u[0],u[1]);
		printf("xx: %f,%f,%f,%f\n", xx[0],xx[1],xx[2],xx[3]);
	}

	if(DEBUG_XU){
		printf("xx_wrap: %f,%f,%f,%f\n", xx[0],xx[1],xx[2],xx[3]);
	}

	if(DEBUG_XU){
		printf("lb: %f,%f,%f,%f\n", cnc_dest_states_lb[0],cnc_dest_states_lb[1],cnc_dest_states_lb[2],cnc_dest_states_lb[3]);
		printf("ub: %f,%f,%f,%f\n", cnc_dest_states_ub[0],cnc_dest_states_ub[1],cnc_dest_states_ub[2],cnc_dest_states_ub[3]);
	}
*/
// -----------


/************************************************************************************************/
/************************************************************************************************/
/* KERNEL-Function: ABSTRACT			parallel algorithm in (X,U)				                            */
/************************************************************************************************/
/************************************************************************************************/
__kernel void abstract(
	__global xu_bags_t*			XU_bags_process, 	// XU Data Main Buffer pointer shared among devices in the same process - Will be available for READ ONLY
	__global xu_bags_t*			XU_bags_local, 		// XU Data Sub-Buffer pointer, a window inside th main buffer - Will be available for READ and WRITE
	__constant ro_bag_t*		RO_bag				    // A read-only shared data bag
) {	

	/* some history lessons !*/

	// 2017.11.30 09:00
	// REBASING THE SUB-BUFFER TO MAIN BUFFER (ASSUMING IT IS ACCESSIBLE = DEVICES SHARE SAME MEMORY LIKE INTEL'S CPU/GPU)
	// WE ALREADY DESIGN BASED ON THIS AND HENCE WRITE OPERATIONS ARE ONLY DONE IN THE RANGE OF THE SUB-BUFFER
	// WE MAY READ FROM THE MAIN BUFFER OUT OF THE BOUNDS OF THE SUB-BUFFER
	// IF THIS FAILS THE KERNEL, THIS MEANS THE IMPLEMENTATION IDENTIFIED OUR TRICK AND MAKE A PROTECTION 
	// THAT DENY AN ACCESS BEYOND THE BOUNDS OF THE SUB-BUFFER
	// OTHER SOLUTION IS TO PROVIDE TWO RW_bag POINTERS ONE FOR MAIN BUFFER WITH READ ACCESS AND OTHER ONE IS WITH READ/WRITE
	// ACCESS TO THE SUB-BUFFER
	// AY WAY I AM NOW LAZY AND TESTING THE FIRST DANGEROUS SOLUTION

	// 2017.11.30 12:00
	// I WAS A BAD IDEA -> THE IMPLEMENTATION DISCOVERED MY TRICK AND IT WILL NOT WORK
	// I HAVE TO DO THIS TWO-BUFFERS JOB !
	// I did and we have two arguments : XU_bags_process and XU_bags_local
	// the global one is a pointer to main buffer with READ only access
	// the local one is the sub-buffer window with READ/WRITE access

	/* ABSTRACTION INFO :: WILL BE REPLACED IN FILE */
	const concrete_t sseta[ssDim] = { @@SS_ETA@@ };
	const concrete_t sslb[ssDim]  = { @@SS_LB@@ };
	const concrete_t ssub[ssDim]  = { @@SS_UB@@ };
	const concrete_t sserr[ssDim] = { @@SS_ERR@@ };	
	const concrete_t iseta[isDim] = { @@IS_ETA@@ };
	const concrete_t islb[isDim]  = { @@IS_LB@@ };
	const concrete_t isub[isDim]  = { @@IS_UB@@ };

	/* flat domain base and indices */
	flat_t		grid_base_x[FLAT_TYPE_SIZE];
	flat_t		grid_base_u[FLAT_TYPE_SIZE];
	flat_t	 		x_flat[FLAT_TYPE_SIZE];
	flat_t	 		u_flat[FLAT_TYPE_SIZE];
	const symbolic_t	universal_idx_x = UNIVERSAL_INDEX_X;
	const symbolic_t	universal_idx_u = UNIVERSAL_INDEX_Y;

	/* concrete values for post/growth computations */
	concrete_t xx[ssDim];
	concrete_t rr[ssDim];
	concrete_t  r[ssDim];
	concrete_t  x[ssDim];
	concrete_t  u[isDim];
	concrete_t cnc_dest_states_lb[ssDim];
	concrete_t cnc_dest_states_ub[ssDim];

	/* an index of the current thread pointing to its correct memory location (including the case of sub-buffering) */
	symbolic_t flat_thread_idx = (universal_idx_u-GLOBAL_OFFSET_Y) + (universal_idx_x-GLOBAL_OFFSET_X)*PROCESS_WIDTH_Y;;
	
	 /* reading and setting the flat-domain base as given by the manager code */
	for(unsigned int i=0; i<FLAT_TYPE_SIZE; i++) {
		grid_base_x[i] = RO_bag->grid_base_x[i];
		grid_base_u[i] = RO_bag->grid_base_u[i];
	}
	flat_assign_singleton_symbolic(x_flat, &universal_idx_x);
	flat_assign_singleton_symbolic(u_flat, &universal_idx_u);
	flat_add(x_flat, x_flat, grid_base_x);
	flat_add(u_flat, u_flat, grid_base_u);

	/* converting my flat indices to concrete-valued n-dimensional values*/
	flat_to_concrete_ss(x_flat, sslb, ssub, sseta, x);
	flat_to_concrete_is(u_flat, islb, isub, iseta, u);


#ifndef MEMORY_EFFICIENT

	/* in case we use an ODE solver. if not, we just call the post function */
#ifdef USE_ODE_SOLVER_POST
	rk4OdeSolver(xx, x, u, 'x');
#else
	post_dynamics(xx, x, u);
#endif	

	/* initializing the radius starting values for the growth bound computation*/
	for (unsigned int i = 0; i<ssDim; i++) {
		r[i] = sseta[i] / 2.0f + sserr[i];
  }

	/* in case we use an ODE solver. if not, we just call the radius function */
#ifdef USE_ODE_SOLVER_RADIUS
	rk4OdeSolver(rr, r, u, 'r');
#else
	radius_dynamics(rr, r, u);
#endif

	/* in case the user provided a post-OARS-calc call-back */
#ifdef HAS_AFTER_OARS_CALLBACK
	post_ODE(xx, rr, x, r, u);
#endif

	/* computing the actual hyper-cube got from the growth bound computation */
	for (unsigned int i = 0; i<ssDim; i++) {
		cnc_dest_states_lb[i] = xx[i] - rr[i] - sserr[i];
		cnc_dest_states_ub[i] = xx[i] + rr[i] + sserr[i];
	}

	/* writing the hyper-cube to the memory bag */
	for (unsigned int i = 0; i<ssDim; i++) {
		XU_bags_local[flat_thread_idx].cnc_dest_states_lb[i] = cnc_dest_states_lb[i];
		XU_bags_local[flat_thread_idx].cnc_dest_states_ub[i] = cnc_dest_states_ub[i];
	}	

#endif // NOT MEMORY_EFFICIENT

	/* put the initial flags to their position in the memory */
	XU_bags_local[flat_thread_idx].flags = get_xu_initial_flags(x, &universal_idx_u);


//------------------------------------------------------------------------------------------------
#ifdef PFACES_USE_MPI	//							M P I
// -----------------------------------------------------------------------------------------------
	// case we use MPI, we need to count the actual post states. We also need to decide 
	// which post states lie outside our domain so that the MPI-process will prepare them
	// for us to be used during the synthesis.

#ifdef HAS_AVOID
	// TODO: once MPI settled, remove this MEMORY access as we already set all memory to zero
	if(is_avoid(x)) { 
		XU_bags_local[flat_thread_idx].num_req_posts = 0;
		return;
	}
#endif

	// is any part of our OARS out of the global problem domain ? we then need to ignore  
	// all posts by leaving all our req_resp flags as zero.
	// TODO: once MPI settled, remove the memory-set-zero of num_req_post as we already set all to zero
	for (unsigned int i = 0; i<ssDim; i++) {
		if (cnc_dest_states_lb[i] < sslb[i] || cnc_dest_states_lb[i] > ssub[i] || cnc_dest_states_ub[i] < sslb[i] || cnc_dest_states_ub[i] > ssub[i]){ 
			XU_bags_local[flat_thread_idx].num_req_posts = 0;
			return;
		}
	}

	flat_t first_cell_in_dim[ssDim][FLAT_TYPE_SIZE];
	flat_t tmp_flat[FLAT_TYPE_SIZE];
	// Read the first_cell_in_dim from RO_bag
	for (unsigned int i = 0; i < ssDim; i++) {
    for (unsigned int j = 0; j < FLAT_TYPE_SIZE; j++) {
      first_cell_in_dim[i][j] = RO_bag->first_cell_in_dim[i][j];
    }
	}

	// Now, we have to symbolize the OARS and check if any post lies outside our local domain
	// but still in the global problem. Here, we need to mark it as requested
	symbolic_t sym_lb[ssDim];
	symbolic_t sym_ub[ssDim];
	symbolic_t dim_posts_count[ssDim];
	symbolic_t posts_count = 1;		
	symbolic_t postcell[ssDim];
	for (unsigned int i = 0; i<ssDim; i++) {
		/* quantize and symbolize */
		sym_lb[i] = (cnc_dest_states_lb[i]-sslb[i]+sseta[i]/2.0f)/sseta[i];
		sym_ub[i] = (cnc_dest_states_ub[i]-sslb[i]+sseta[i]/2.0f)/sseta[i];

		/* compute width per dimension */
		dim_posts_count[i] = sym_ub[i]-sym_lb[i]+1;

		/* update number of posts */
		posts_count *= dim_posts_count[i];
		postcell[i]=0;
	}

	flat_t post[FLAT_TYPE_SIZE];
	symbolic_t tmp_sym;
	symbolic_t identified_req_posts = 0;
	uint my_posts_req_resp[MAX_POSTS_COUNT/(sizeof(uint) * 8)];

	// initiate a zero-valued copy of the bit mask	
	for(unsigned int k=0; k<MAX_POSTS_COUNT/(sizeof(uint) * 8); k++) {
		my_posts_req_resp[k]=0;	
  }

	// for each post, compute the symbolic post value and check if out of bound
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
		
		// Now we have the post, if it is out of our domain, mark it as requested
		/* TODO: is this sufficient for large global space ? you have to divide it and do many enqueues */			
		if((post[0] > (GLOBAL_OFFSET_X+PROCESS_WIDTH_X-1)) || (post[0] < GLOBAL_OFFSET_X)) {
		
			// if not exceeding the UNIVERSAL_X_RANGE => it lies within another neighboring MPI process !
			if(!((post[0] > (UNIVERSAL_OFFSET_X+UNIVERSAL_WIDTH_X-1)) || (post[0] < UNIVERSAL_OFFSET_X))) { 

				symbolic_t myUIntIndex = (symbolic_t)(k/(sizeof(uint) * 8));
				uint myBitMask = 1 << (k%(sizeof(uint) * 8));		
				my_posts_req_resp[myUIntIndex] = my_posts_req_resp[myUIntIndex] | myBitMask;
				identified_req_posts++;
			}

		}
	}

	// submit the request masks
	if(identified_req_posts != 0){ 
		XU_bags_local[flat_thread_idx].num_req_posts = identified_req_posts;

		for(unsigned int k=0; k<MAX_POSTS_COUNT/(sizeof(uint) * 8); k++) {
			XU_bags_local[flat_thread_idx].posts_req_resp[k] = my_posts_req_resp[k];
    }
	} else { // TODO: once MPI settled, remove the memory-set-zero of num_req_post as we already set all to zero	  
		XU_bags_local[flat_thread_idx].num_req_posts = 0;
	}
// -----------------------------------------------------------------------------------------------
#endif	//										M P I
// -----------------------------------------------------------------------------------------------
	return;
}
