/* Half-precision is a feauture allowed by some GPUs - make sure to check for its support first.*/
/* This directive enables half-precision for storage with floats as base for openCl functions.*/
/* In case you want to use this, send the define USE_HALF_FLOATS in while compiling this kernel.*/
#ifdef USE_HALF_FLOATS
	#pragma OPENCL EXTENSION cl_khr_fp16 : enable
#endif

/* change this to control the upper bound on posts showing an error if number of posts went beyond it */
#define MAX_POSTS_COUNT @@MAX_POSTS_COUNT@@

/* this is the bigInt base type */
#define FLAT_TYPE @@FLAT_DATA_TYPE@@

/* this is the length of bigInt array */
#define FLAT_TYPE_SIZE @@BIGINT_SIZE@@

/* those are the used data types to represent flat (flattned deimentional), symbolic (multi dimentional integers) and concrete (real) values */
#define concrete_t @@CONCRETE_DATA_TYPE@@
#define symbolic_t @@SYMBOLIC_DATA_TYPE@@
#define flat_t FLAT_TYPE

/* the sampling period TAU used to solve the ODE in case we use an ODE solver */
#define SAMPLING_PERIOD @@SAMPLING_PERIOD@@

/* the diemnsions of the state space and input spcae */
#define ssDim @@SSDIM@@
#define isDim @@ISDIM@@

/* some flags to instruct the OpenCL compiler */
@@DEFINE_USE_DOUBLE_PRECISION@@

/* indicatiors for whether we use ODE solvers ior not + whether to use code only or not*/
@@DEFINE_USE_ODE_SOLVER_POST@@
@@DEFINE_CODE_ONLY_SOLVER_POST@@
@@DEFINE_USE_ODE_SOLVER_RADIUS@@
@@DEFINE_CODE_ONLY_SOLVER_RADIUS@@

/* indicatiors for whether this is a reacchability problem of a safety problem */
@@DEFINE_HAS_TARGET@@
#define TARGET_COUNT @@TARGET_COUNT@@
@@DEFINE_HAS_SAFE@@
#define SAFE_COUNT @@SAFE_COUNT@@
@@DEFINE_HAS_AVOID@@
#define AVOID_COUNT @@AVOID_COUNT@@

#ifdef HAS_TARGET
	#ifdef HAS_SAFE
		#error "This kernel works either for safety specification or reachibility specification not both at the same time"
	#endif
#endif

#include "pfaces.cl"

/* the dynamics post function used by the ODE solver */
/* do we use halfs with floats as base ? */
#ifdef USE_HALF_FLOATS
void post_dynamics(concrete_t* xxold, concrete_t* xold, concrete_t* uold) {
	float xx[ssDim], x[ssDim], u[isDim];
	@@POST_DYNAMICS_INIT_CODE@@
	for (int i = 0; i < ssDim; i++) x[i] = vload_half(0, &xold[i]);
	for (int i = 0; i < isDim; i++) u[i] = vload_half(0, &uold[i]);
#else
void post_dynamics(concrete_t* xx, concrete_t* x, concrete_t* u) {
	@@POST_DYNAMICS_INIT_CODE@@
#endif
#ifndef USE_CODE_ONLY_POST
	@@POST_DYNAMICS@@
#endif
#ifdef USE_HALF_FLOATS
	for (int i = 0; i < ssDim; i++) vstore_half(xx[i], 0, &xxold[i]);
#endif
	@@POST_DYNAMICS_FINISH_CODE@@
}

/* the dynamics growth bound used to compute the OARS */
/* do we use halfs with floats as base ? */
#ifdef USE_HALF_FLOATS
void radius_dynamics(concrete_t* rrold, concrete_t* rold, concrete_t* uold) {	
	float rr[ssDim], r[ssDim], u[isDim];
	@@RADIUS_DYNAMICS_INIT_CODE@@
	for (int i = 0; i < ssDim; i++) r[i] = vload_half(0, &rold[i]);
	for (int i = 0; i < isDim; i++) u[i] = vload_half(0, &uold[i]);
#else
void radius_dynamics(concrete_t* rr, concrete_t* r, concrete_t* u) {
	@@RADIUS_DYNAMICS_INIT_CODE@@
#endif	
#ifndef USE_CODE_ONLY_RADIUS
	@@RADIUS_DYNAMICS@@
#endif
#ifdef USE_HALF_FLOATS
	for (int i = 0; i < ssDim; i++) vstore_half(rr[i], 0, &rrold[i]);
#endif
	@@RADIUS_DYNAMICS_FINISH_CODE@@
}

/* in clude the RUNG-KUTTA SOLVER*/
#include "rk4ode.cl"

/* in case this is a reachability problem */
#ifdef HAS_TARGET
char is_target(concrete_t* x) {
	concrete_t  target[TARGET_COUNT][ssDim][2] = { @@TARGET_DATA@@};
	for (unsigned int k = 0; k < TARGET_COUNT; k++) {
		for (unsigned int i = 0; i < ssDim; i++) {
			if (x[i]<target[k][i][0] || x[i]>target[k][i][1]) {
				return 0;
			}
		}
	}
	return 1;
}
#endif

/* in case this is a safety problem */
#ifdef HAS_SAFE
char is_safe(concrete_t* x) {
	concrete_t  safe[SAFE_COUNT][ssDim][2] = { @@SAFE_DATA@@};
	for (unsigned int k = 0; k < SAFE_COUNT; k++) {
		for (unsigned int i = 0; i < ssDim; i++) {
			if (x[i]<safe[k][i][0] || x[i]>safe[k][i][1]) {
					return 0;
			}
		}
	}
	return 1;
}
#endif

/* in case some parts of the state space need to be avoided/excluded from the analysis */
#ifdef HAS_AVOID
char is_avoid(concrete_t* x) {
	concrete_t  avoid[AVOID_COUNT][ssDim][2] = { @@AVOID_DATA@@};
	for (unsigned int k = 0; k < AVOID_COUNT; k++) {
		char belongs_to_this_avoid = 1;
		for (unsigned int i = 0; i < ssDim; i++) {
			if (x[i]<avoid[k][i][0] || x[i]>avoid[k][i][1]) {
				belongs_to_this_avoid = 0;
			}
		}
		if (belongs_to_this_avoid == 1)
			return 1;
	}
	return 0;
}
#endif

/* the bag that holds information for abstraction and synthesis */
typedef struct __attribute__((packed)) xu_bag {
#ifndef MEMORY_EFFICIENT
	/* Transition cone*/
	concrete_t  cnc_dest_states_lb[ssDim];
	concrete_t  cnc_dest_states_ub[ssDim];
#endif
	char	flags;		/*	mult-ipurpose 8-bits flags:		 GENERAL:	| is_Z(k) | is_PiZ+ | is_Z(k-1) | is_PiZ- | +/- | isX_A | isX_S | isX_T | */
						/*								REACHABILITY:                                                           | FPchk | is_C  | */
						/*								      SAFETY:                                                                   | FPchk | */
#ifdef PFACES_USE_MPI
	symbolic_t num_req_posts;
	uint posts_req_resp[MAX_POSTS_COUNT/(sizeof(uint) * 8)];
#endif
} xu_bag_t;

/* a memory bag used for constant memor (RO: Read Only)*/
typedef struct __attribute__((packed)) ro_bag {
	flat_t		grid_base_x[FLAT_TYPE_SIZE];
	flat_t		grid_base_u[FLAT_TYPE_SIZE];
} ro_bag_t;



/************************************************************************************************/
/************************************************************************************************/
/* KERNEL-Function: ABSTRACT			parallel algorrithm in (X,U)				            */
/************************************************************************************************/
/************************************************************************************************/
__kernel void abstract(
	__global char*			XU_bags_process, 	// XU Data Main Buffer pointer shared among devices in the same process - Will be availble for READ ONLY
	__global char*			XU_bags_local, 		// XU Data Sub-Buffer pointer, a window inside th main buffer - Will be availble for READ and WRITE
	__constant char*		RO_bag				// A read-only shared data bag
) {	

	/* some history lessons !*/

	// 2017.11.30 09:00
	// REBASING THE SUB-BUFFER TO MAIN BUFFER (ASSUMING IT IS ACCESIBLE = DEVICES SHARE SAME MEMEORY LIKE INTEL'S CPU/GPU)
	// WE ALREADY DESIGN BASED ON THIS AND HENCE WRITE OPERATIONS ARE ONLY DONE IN THE RANGE OF THE SUB-BUFFER
	// WE MAY READ FROM THE MAIN BUFFER OUT OF THE BOUNDS OF THE SUB-BUFFER
	// IF THIS FAILS THE KERNEL, THIS MEANS THE IMPLEMENTATION IDENTIFIED OUR TRICK AND MAKE A PROTECTION 
	// THAT DENY AN ACCESS BEYOND THE BOUNDS OF THE SUB-BUFFER
	// OTHER SOULTION IS TO PROVIDE TWO RW_bag POINTERS ONE FOR MAIN BUFFER WITH READ ACCESS AND OTHER ONE IS WITH READ/WRITE
	// ACCESS TO THE SUB-BUFFER
	// AY WAY I AM NOW LAZY AND TESTING THE FIRST DANGEROUS SOLUTION

	// 2017.11.30 12:00
	// I WAS A BAD IDEA -> THE IMPLEMENTATION DISCOVERED MY TRICK AND IT WILL NOT WORK
	// I HAVE TO DO THIS TWO-BUFFERS JOB !
	// I did and we have two arguments : XU_bags_process and XU_bags_local
	// the global one is a pointer to main buffer with READ only access
	// the local one is the sub-buffer window with READ/WRITE access



	/* ABSTRACTION INFO :: WILL BE REPLACED IN FILE */
	__private concrete_t sseta[ssDim] = { @@SS_ETA@@ };
	__private concrete_t sslb[ssDim]  = { @@SS_LB@@ };
	__private concrete_t ssub[ssDim]  = { @@SS_UB@@ };
	__private concrete_t sserr[ssDim] = { @@SS_ERR@@ };	
	__private concrete_t iseta[isDim] = { @@IS_ETA@@ };
	__private concrete_t islb[isDim]  = { @@IS_LB@@ };
	__private concrete_t isub[isDim]  = { @@IS_UB@@ };
	__private concrete_t iserr[isDim] = { @@IS_ERR@@ };

	/* flat domain base and indicies */
	__private flat_t		grid_base_x[FLAT_TYPE_SIZE];
	__private flat_t		grid_base_u[FLAT_TYPE_SIZE];
	__private flat_t	 		x_flat[FLAT_TYPE_SIZE];
	__private flat_t	 		u_flat[FLAT_TYPE_SIZE];
	__private symbolic_t	universal_idx_x;
	__private symbolic_t	universal_idx_u;

	/* concrete values for post/growth computations */
	__private concrete_t xx[ssDim];
	__private concrete_t rr[ssDim];
	__private concrete_t  r[ssDim];
	__private concrete_t  x[ssDim];
	__private concrete_t  u[isDim];
	__private concrete_t cnc_dest_states_lb[ssDim];
	__private concrete_t cnc_dest_states_ub[ssDim];

	/* an index of the current thread pointing to its correct memory location*/
	__private symbolic_t flat_thread_idx;

	/* a byte to collect flags before writing to memory */
	__private char flags;

	/* getting my global position */
	universal_idx_x = UNIVERSAL_INDEX_X;
	universal_idx_u = UNIVERSAL_INDEX_Y;

	/* what is my memory position (including the case of sub-buffering) */
	flat_thread_idx = (universal_idx_u-GLOBAL_OFFSET_Y) + (universal_idx_x-GLOBAL_OFFSET_X)*PROCESS_WIDTH_Y;
	

	/* reading and seetting the flat=domain base as given by the manager code */
	for(unsigned int i=0; i<FLAT_TYPE_SIZE; i++){
		grid_base_x[i] = ((__constant ro_bag_t*)RO_bag)[0].grid_base_x[i];
		grid_base_u[i] = ((__constant ro_bag_t*)RO_bag)[0].grid_base_u[i];
	}
	flat_assign_singleton_symbolic(x_flat, &universal_idx_x);
	flat_assign_singleton_symbolic(u_flat, &universal_idx_u);
	flat_add(x_flat, x_flat, grid_base_x);
	flat_add(u_flat, u_flat, grid_base_u);

	/* converting my flat indicies to concrete-valued n-dimentional values*/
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
	for (unsigned int i = 0; i<ssDim; i++)
		r[i] = sseta[i] / 2.0 + sserr[i];

	/* in case we use an ODE solver. if not, we just call the radius function */
#ifdef USE_ODE_SOLVER_RADIUS
	rk4OdeSolver(rr, r, u, 'r');
#else
	radius_dynamics(rr, r, u);
#endif
	

	/* computing the actual hyber-cube got from the growth bound computation */
	for (unsigned int i = 0; i<ssDim; i++) {
		cnc_dest_states_lb[i] = xx[i] - rr[i] - sserr[i];
		cnc_dest_states_ub[i] = xx[i] + rr[i] + sserr[i];
	}

	/* writing the hyper-cube to the memory bag */
	for (unsigned int i = 0; i<ssDim; i++) {
		((__global xu_bag_t*)XU_bags_local)[flat_thread_idx].cnc_dest_states_lb[i] = cnc_dest_states_lb[i];
		((__global xu_bag_t*)XU_bags_local)[flat_thread_idx].cnc_dest_states_ub[i] = cnc_dest_states_ub[i];
	}	

#endif

	/* initialize flags : all off*/
	flags = 0x00;

	/* is reachibility problem ?: set target-bit in the flags if this (x,u) has x in taget set */
#ifdef HAS_TARGET
	__private char x_in_target = is_target(x);
	if(x_in_target)
		flags |= 0b10000001;
	else
		flags &= 0b01111110;
#endif

	/* is safety problem ?: set safe-bit in the flags if this (x,u) has x in taget set */
#ifdef HAS_SAFE
	__private char x_in_safe = is_safe(x);
	if(x_in_safe)
		flags |= 0b10000010;
	else
		flags &= 0b01111101;
#endif

	// am i the leader of the group (x,:) ?
	if(universal_idx_u == 0){ 
		/* is reachability problem ? */
#ifdef HAS_SAFE
		if(x_in_safe)
			flags |= 0b00010000;	/* set isPi- = 1*/
#endif
		/* is safety problem ? */
#ifdef HAS_TARGET
		if(x_in_target)
			flags |= 0b00010000;	/* set isPi- = 1*/
#endif
	}


	/* oh, if this (x,u) has x to be avoided, neglect all flags and set it as avoid 0x04 */
#ifdef HAS_AVOID
	__private char x_in_avoid = is_avoid(x);
	if(x_in_avoid)
		flags = 0b00000100;
#endif

	/* put the flags to their position in the memory */
	((__global xu_bag_t*)XU_bags_local)[flat_thread_idx].flags = flags;


//------------------------------------------------------------------------------------------------
#ifdef PFACES_USE_MPI	//							M P I
// -----------------------------------------------------------------------------------------------
	// case we use MPI, we need to count the actual post states. We also need to decide 
	// which post states lie outside our domain so that the MPI-process will prepare them
	// for us to be used during the synthesis.

#ifdef HAS_AVOID
	// TODO: once MPI settled, remove this MEMORY access as we already set all memeory to zero
	if(x_in_avoid){ 
		((__global xu_bag_t*)XU_bags_local)[flat_thread_idx].num_req_posts = 0;
		return;
	}
#endif

	// is any part of our OARS out of the global problem domain ? we then need to ignore  
	// all posts by leaving all our req_resp flags as zero.
	// TODO: once MPI settled, remove the memory-set-zero of num_req_post as we already set all to zero
	for (unsigned int i = 0; i<ssDim; i++){
		if (cnc_dest_states_lb[i] < sslb[i] || cnc_dest_states_lb[i] > ssub[i] || cnc_dest_states_ub[i] < sslb[i] || cnc_dest_states_ub[i] > ssub[i]){ 
			((__global xu_bag_t*)XU_bags_local)[flat_thread_idx].num_req_posts = 0;
			return;
		}
	}
			

	// prepare symbolic widths of dimensions. 
	// This become shandy for computing the symbolic reachable set 
	__private int sign_l, sign_u;
	__private symbolic_t no_l, no_u;
	__private symbolic_t grid_points_count[ssDim];
	__private flat_t first_cell_in_dim[ssDim][FLAT_TYPE_SIZE];
	__private flat_t tmp_flat[FLAT_TYPE_SIZE];
	for (unsigned int i = 0; i<ssDim; i++) {
		
		sign_l = (sslb[i] > 0) ? 1 : ((sslb[i] < 0) ? -1 : 0);
		sign_u = (ssub[i] > 0) ? 1 : ((ssub[i] < 0) ? -1 : 0);	
		
		no_l = round(fabs(sslb[i])/sseta[i]);
		no_u = round(fabs(ssub[i])/sseta[i]);
			
		grid_points_count[i] = sign_u*no_u-sign_l*no_l+1;

		if(i == 0)
			flat_assign_one(first_cell_in_dim[i]);
		else{
			flat_assign_singleton_symbolic(tmp_flat, &grid_points_count[i-1]);
			flat_mul(first_cell_in_dim[i],first_cell_in_dim[i-1],tmp_flat);
		}
	}

	// Now, we have to symbolize the OARS and check if any post lies outside our local domain
	// but still in the global problem. Here, we need to mark it as requested
	__private symbolic_t sym_lb[ssDim];
	__private symbolic_t sym_ub[ssDim];
	__private symbolic_t dim_posts_count[ssDim];
	__private symbolic_t posts_count = 1;		
	__private symbolic_t postcell[ssDim];
	for (unsigned int i = 0; i<ssDim; i++){
		/* quantize and symbolize */
		sym_lb[i] = (cnc_dest_states_lb[i]-sslb[i]+sseta[i]/2.0)/sseta[i];
		sym_ub[i] = (cnc_dest_states_ub[i]-sslb[i]+sseta[i]/2.0)/sseta[i];

		/* compute width per dimension */
		dim_posts_count[i] = sym_ub[i]-sym_lb[i]+1;

		/* update number of posts */
		posts_count *= dim_posts_count[i];
		postcell[i]=0;
	}

	__private flat_t post[FLAT_TYPE_SIZE];
	__private symbolic_t tmp_sym;
	__private symbolic_t identified_req_posts = 0;
	__private uint my_posts_req_resp[MAX_POSTS_COUNT/(sizeof(uint) * 8)];

	// initiate a zero-valued copy of the bit mask	
	for(unsigned int k=0; k<MAX_POSTS_COUNT/(sizeof(uint) * 8); k++)
		my_posts_req_resp[k]=0;	

	// for each post, compute the symbolic post value and check if out of bound
	for(unsigned int k=0; k<posts_count; k++) {
		/* compute the symbolic index of the post from its flat index */
		flat_assign_zero(post);
		for(int i=0; i<ssDim; i++){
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
		if((post[0] > (GLOBAL_OFFSET_X+PROCESS_WIDTH_X-1)) || (post[0] < GLOBAL_OFFSET_X)){
		
			// if not exceeding the UNIVERSAL_X_RANGE => it lies within another neiboring MPI process !
			if(!((post[0] > (UNIVERSAL_OFFSET_X+UNIVERSAL_WIDTH_X-1)) || (post[0] < UNIVERSAL_OFFSET_X))){ 

				__private symbolic_t myUIntIndex = (symbolic_t)(k/(sizeof(uint) * 8));
				__private uint myBitMask = 1 << (k%(sizeof(uint) * 8));		
				my_posts_req_resp[myUIntIndex] = my_posts_req_resp[myUIntIndex] | myBitMask;
				identified_req_posts++;
			}

		}
	}

	// submit the request masks
	if(identified_req_posts != 0){ 
		((__global xu_bag_t*)XU_bags_local)[flat_thread_idx].num_req_posts = identified_req_posts;

		for(unsigned int k=0; k<MAX_POSTS_COUNT/(sizeof(uint) * 8); k++)
			((__global xu_bag_t*)XU_bags_local)[flat_thread_idx].posts_req_resp[k] = my_posts_req_resp[k];
	}
	// TODO: once MPI settled, remove the memory-set-zero of num_req_post as we already set all to zero
	else{ 
		((__global xu_bag_t*)XU_bags_local)[flat_thread_idx].num_req_posts = 0;
	}
// -----------------------------------------------------------------------------------------------
#endif	//										M P I
// -----------------------------------------------------------------------------------------------
	return;
}


/************************************************************************************************/
/************************************************************************************************/
/* KERNEL-Function: SYNTHESIZE			parallel algorithm in (X,U)							    */
/************************************************************************************************/
/************************************************************************************************/
__kernel void synthesize(
	__global char*			XU_bags_process, 	// XU Data Main Buffer pointer shared among all devices in the process - Will be availble for READ ONLY
	__global char*			XU_bags_local, 		// XU Data Sub-Buffer pointer, a window inside th main buffer - Will be availble for READ and WRITE
	__constant char*		RO_bag				// A read-only shared data bag
) {

	/* ABSTRACTION INFO :: WILL BE REPLACED IN FILE */
	__private concrete_t sseta[ssDim] = { @@SS_ETA@@ };
	__private concrete_t sslb[ssDim]  = { @@SS_LB@@ };
	__private concrete_t ssub[ssDim]  = { @@SS_UB@@ };

#ifdef MEMORY_EFFICIENT
	__private concrete_t sserr[ssDim] = { @@SS_ERR@@ };	
	__private concrete_t iseta[isDim] = { @@IS_ETA@@ };
	__private concrete_t islb[isDim]  = { @@IS_LB@@ };
	__private concrete_t isub[isDim]  = { @@IS_UB@@ };
	__private concrete_t iserr[isDim] = { @@IS_ERR@@ };
	__private flat_t	 grid_base_x[FLAT_TYPE_SIZE];
	__private flat_t	 grid_base_u[FLAT_TYPE_SIZE];
	__private flat_t	 x_flat[FLAT_TYPE_SIZE];
	__private flat_t	 u_flat[FLAT_TYPE_SIZE];
	__private concrete_t xx[ssDim];
	__private concrete_t rr[ssDim];
	__private concrete_t  r[ssDim];
	__private concrete_t  x[ssDim];
	__private concrete_t  u_conc[isDim];
#endif

	/* my global X Id */
	__private symbolic_t universal_idx_x;

	/* variables to the previously computed hyber cube for growth bound */
	__private concrete_t cnc_dest_states_lb[ssDim];
	__private concrete_t cnc_dest_states_ub[ssDim];

	/* variables used for discrete abstraction */
	__private symbolic_t no_l, no_u;
	__private symbolic_t sym_lb[ssDim];
	__private symbolic_t sym_ub[ssDim];
	__private symbolic_t dim_posts_count[ssDim];
	__private symbolic_t posts_count;	
	__private symbolic_t postcell[ssDim];
	__private symbolic_t grid_points_count[ssDim];
	__private flat_t first_cell_in_dim[ssDim][FLAT_TYPE_SIZE];
	__private flat_t post[FLAT_TYPE_SIZE];			

	/* variavles for flags */
	__private char x_flags;
	__private bool is_any_xu_changed_in_Z = false;							/* are any of our (x,u) changed in Z from last time ? we use this as check for the FP */
	__private char post_x_flags;
	__private char xu_flags;
	__private bool all_posts_in_Z;
	
	// is there one u that makes (x,u) outside ? [recheck]
	__private bool is_there_one_u = false;
	
	/* memory indicies to access several locations */	
	__private symbolic_t x_thread_idx, xu_thread_idx, post_thread_idx;

	/* some temp variables */
	__private flat_t tmp_flat[FLAT_TYPE_SIZE];
	__private int sign_l, sign_u;
	__private symbolic_t tmp_sym;

	/* getting my global id */
	universal_idx_x = UNIVERSAL_INDEX_X;
	

	/* setting thread index for memory access taking care of sub-buffering*/
	x_thread_idx = (0-GLOBAL_OFFSET_Y) + (universal_idx_x-GLOBAL_OFFSET_X)*PROCESS_WIDTH_Y;
	x_flags = ((__global xu_bag_t*)XU_bags_local)[x_thread_idx].flags;

	/* prepare symbolic widths of dimensions*/
	for (unsigned int i = 0; i<ssDim; i++) {
		sign_l = (sslb[i] > 0) ? 1 : ((sslb[i] < 0) ? -1 : 0);
		sign_u = (ssub[i] > 0) ? 1 : ((ssub[i] < 0) ? -1 : 0);			
		no_l = round(fabs(sslb[i])/sseta[i]);
		no_u = round(fabs(ssub[i])/sseta[i]);
			
		grid_points_count[i] = sign_u*no_u-sign_l*no_l+1;

		if(i == 0)
			flat_assign_one(first_cell_in_dim[i]);
		else{
			flat_assign_singleton_symbolic(tmp_flat, &grid_points_count[i-1]);
			flat_mul(first_cell_in_dim[i],first_cell_in_dim[i-1],tmp_flat);
		}
	}

#ifdef MEMORY_EFFICIENT
	for(unsigned int i=0; i<FLAT_TYPE_SIZE; i++){
		grid_base_x[i] = ((__constant ro_bag_t*)RO_bag)[0].grid_base_x[i];
		grid_base_u[i] = ((__constant ro_bag_t*)RO_bag)[0].grid_base_u[i];
	}
#endif
	
	/* looping over all Us in the set (x,:) */
	for(unsigned long u=0; u < PROCESS_WIDTH_Y; u++){

		/* compute memory thread index for current (x,u)*/
		xu_thread_idx = (u-GLOBAL_OFFSET_Y) + (universal_idx_x-GLOBAL_OFFSET_X)*PROCESS_WIDTH_Y;
		
		/* reading our xu_flags */
		xu_flags = ((__global xu_bag_t*)XU_bags_local)[xu_thread_idx].flags;/* MODIFIED + CORRECTED TO NEW MEMORY LAYOUT WITH SUB-BUFFERS*/ 

// If using MPI, load the post-req-resp masks to be used during synthesis
// -----------------------------------------------------------------------------------------------
#ifdef PFACES_USE_MPI //							M P I	
// -----------------------------------------------------------------------------------------------
		__private uint my_posts_req_resp[MAX_POSTS_COUNT/(sizeof(uint) * 8)];

		// initiate a zero-valued copy of the bit mask	
		for(unsigned int k=0; k<MAX_POSTS_COUNT/(sizeof(uint) * 8); k++)
			my_posts_req_resp[k]=((__global xu_bag_t*)XU_bags_local)[xu_thread_idx].posts_req_resp[k];	
// -----------------------------------------------------------------------------------------------
#endif	//											M P I
// -----------------------------------------------------------------------------------------------

		/* for each post-state: check piZ */
		all_posts_in_Z = true;

#ifdef MEMORY_EFFICIENT
		/* reading and seetting the flat=domain base as given by the manager code */
		flat_assign_singleton_symbolic(x_flat, &universal_idx_x);
		flat_assign_singleton_symbolic(u_flat, &u);
		flat_add(x_flat, x_flat, grid_base_x);
		flat_add(u_flat, u_flat, grid_base_u);

		/* converting my flat indicies to concrete-valued n-dimentional values*/
		flat_to_concrete_ss(x_flat, sslb, ssub, sseta, x);
		flat_to_concrete_is(u_flat, islb, isub, iseta, u_conc);

		/* in case we use an ODE solver. if not, we just call the post function */
		#ifdef USE_ODE_SOLVER_POST
		rk4OdeSolver(xx, x, u_conc, 'x');
		#else
		post_dynamics(xx, x, u_conc);
		#endif	

		/* initializing the radius starting values for the growth bound computation*/
		for (unsigned int i = 0; i<ssDim; i++)
			r[i] = sseta[i] / 2.0 + sserr[i];

		/* in case we use an ODE solver. if not, we just call the radius function */
		#ifdef USE_ODE_SOLVER_RADIUS
		rk4OdeSolver(rr, r, u_conc, 'r');
		#else
		radius_dynamics(rr, r, u_conc);
		#endif
	

		/* computing the actual hyber-cube got from the growth bound computation */
		for (unsigned int i = 0; i<ssDim; i++) {
			cnc_dest_states_lb[i] = xx[i] - rr[i] - sserr[i];
			cnc_dest_states_ub[i] = xx[i] + rr[i] + sserr[i];
		}
#endif

		/* symbolizing the post hyper-rectangle*/
		posts_count = 1;		
		for (unsigned int i = 0; i<ssDim; i++){

#ifndef MEMORY_EFFICIENT
			/* read the hyber cube*/
			cnc_dest_states_lb[i] = ((__global xu_bag_t*)XU_bags_local)[xu_thread_idx].cnc_dest_states_lb[i];
			cnc_dest_states_ub[i] = ((__global xu_bag_t*)XU_bags_local)[xu_thread_idx].cnc_dest_states_ub[i];
#endif
			/* is out of domain ? */
			if (cnc_dest_states_lb[i] < sslb[i] || cnc_dest_states_lb[i] > ssub[i] || cnc_dest_states_ub[i] < sslb[i] || cnc_dest_states_ub[i] > ssub[i]) {
				all_posts_in_Z = false;
				posts_count = 0;
				break;
			}

			/* quantize and symbolize */
			sym_lb[i] = (cnc_dest_states_lb[i]-sslb[i]+sseta[i]/2.0)/sseta[i];
			sym_ub[i] = (cnc_dest_states_ub[i]-sslb[i]+sseta[i]/2.0)/sseta[i];

			/* compute width per dimension */
			dim_posts_count[i] = sym_ub[i]-sym_lb[i]+1;

			/* update number of posts */
			posts_count *= dim_posts_count[i];
			postcell[i]=0;			
		}
	
		/* give the user a warning if we exceed number of posts expected : an increase beyong max makes the kernel slower
		users then may need to use a shorter sampling time or different quntization parameters */
#ifdef DEBUG
		if (posts_count > MAX_POSTS_COUNT) {
			printf("\nWarning: one (x,u) has number of posts that exceeds recommended MAX_POSTS_COUNT!\n");
		}
#endif

		for(unsigned int k=0; k<posts_count; k++) {

			/* compute the symbolic index of the post from its flat index */
			flat_assign_zero(post);
			for(int i=0; i<ssDim; i++){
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
			if(post[0] > UNIVERSAL_WIDTH_X-1){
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
			// => it lies within another neiboring MPI process !
			if(
			  ((post[0] > (GLOBAL_OFFSET_X+PROCESS_WIDTH_X-1)) || (post[0] < GLOBAL_OFFSET_X)) &&
			  (!((post[0] > (UNIVERSAL_OFFSET_X+UNIVERSAL_WIDTH_X-1)) || (post[0] < UNIVERSAL_OFFSET_X)))
			  ){ 
					// Now we should get the data set by the MPI in the masks
					__private symbolic_t myUIntIndex = (symbolic_t)(k/(sizeof(uint) * 8));
					__private uint myBitMask = 1 << (k%(sizeof(uint) * 8));		
					
					// if not flaged, it is bad !
					if(!(my_posts_req_resp[myUIntIndex] & myBitMask)){ 
						all_posts_in_Z = false;
						break;
					}
			}else{ 
				// Now we are in our local are and we should get the data from our memory as usual
				post_x_flags = ((__global xu_bag_t*)XU_bags_process)[post_thread_idx].flags;
				if(post_x_flags & 0b00000100){ 
					all_posts_in_Z = false;					
					break;
				}
				if(x_flags & 0b00001000){				
					// use: is_PiZ+
					if(!(post_x_flags & 0b01000000)){ 
						all_posts_in_Z = false;
						break;
					}
				}else{ 				
					// use: is_PiZ-
					if(!(post_x_flags & 0b00010000)){ 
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
			/* we will be interessted in the is_Pi flag ! */
			post_x_flags = ((__global xu_bag_t*)XU_bags_process)[post_thread_idx].flags;
	
			/* is the post an avoid ? : no need to continue with other posts  and this (x,u) will get out of Z. */
			if(post_x_flags & 0b00000100){ 
				all_posts_in_Z = false;
				break;
			}

			/* now we check the is_Pi flag to know whether this post state of has any (x,:) in the Z set */
			/* the sign +/- is used to alternate between sequential execution of the kernel */
			if(x_flags & 0b00001000){				
				// use: is_PiZ+
				if(!(post_x_flags & 0b01000000)){ 
					all_posts_in_Z = false;
					break;
				}

			}else{ 				
				// use: is_PiZ-
				if(!(post_x_flags & 0b00010000)){ 
					all_posts_in_Z = false;
					break;
				}

			}
#endif			
		}

		/* now we are done with all posts ! we collect and save data */
		/* are all of them in Z ? we need to declare that isPiZ need to be set in local x_flags */
		if(all_posts_in_Z){
			is_there_one_u = true;
		}

		/* is it a reachability problem ?
		Consider control actions only when they appear in the first time by looking to the last FP */
#ifdef HAS_TARGET		
		/* is isPiZ changed (i.e., is last FP witnesed X entering (for the first time) to Z for some Us) ? = first time to enter the Z */
		if (
			( (x_flags & 0b00001000) &&  (x_flags & 0b01000000) && !(x_flags & 0b00010000)) ||	/*mode +, is_PiZ+ = 1 and is_PiZ- = 0*/
			(!(x_flags & 0b00001000) && !(x_flags & 0b01000000) &&  (x_flags & 0b00010000))		/*mode -, is_PiZ+ = 0 and is_PiZ- = 1*/
			) {
			/* is mu U was one of those causing X to enter in Z ? = (i entered Z last time but not the one before it)*/
			if (xu_flags & 0b10000000)
				xu_flags |= 0b00000001;
		}
#endif


		/* shifting older isZ one to is(k-1) and store new one in isZ(k) */
		if(xu_flags & 0b10000000)
			xu_flags |= 0b00100000;
		else
			xu_flags &= 0b11011111;

		/* set me as a member of the nex Z or not */
		if(all_posts_in_Z)
			xu_flags |= 0b10000000;			
		else
			xu_flags &= 0b01111111;


		// it is not avoid and has the membership in Z changed for this (x,u)?
		// then we need to declare this to be set later in the x_flags
		if (((xu_flags << 2)&0x80) ^ (xu_flags & 0x80)) {
			if (!(xu_flags & 0b00000100)){ 
				is_any_xu_changed_in_Z = true;
			}				
		}

		/* update if not in avoid
		   if it is in avvoid, it stays as it is and no chnages happen to it
		   regarding the shifting and setting new ! */
		if(!(xu_flags & 0b00000100))
			((__global xu_bag_t*)XU_bags_local)[xu_thread_idx].flags = xu_flags;

		/* if this is u=0, update the x_flags so that it gets latest version
		   note this does not change the +/- */
		if(u == 0){ 
			x_flags = xu_flags;
		}
	}

	/*	|is_Z(k)|is_PiZ+|is_Z(k-1)|is_PiZ-|+-|isX_A|isX_S|isX_T|*/
	if(x_flags & 0b00001000){
		/*we are in +. we use - */
		if(is_there_one_u){
			x_flags |= 0b00010000;	/* set isPi- = 1*/
			x_flags &= 0b11110111;	/* set -*/
		}
		else{ 
			x_flags &= 0b11101111;	/* set isPi- = 0*/
			x_flags &= 0b11110111;	/* set -*/
		}		
	}else{ 
		/*we are in -. we use + */
		if(is_there_one_u){ 
			x_flags |= 0b01000000;	/* set isPi+ = 1*/
			x_flags |= 0b00001000;	/* set +*/
		}
		else{ 
			x_flags &= 0b10111111;	/* set isPi+ = 0*/
			x_flags |= 0b00001000;	/* set +*/
		}
	}


	if(is_any_xu_changed_in_Z){ 
#ifdef HAS_TARGET
		// this kernel now uses reachability and the safe_bit is unused
		// we use this bit for the FP check result for all (current x, u)
		x_flags |= 0b00000010;
#endif	
#ifdef HAS_SAFE
		// this kernel now uses safety and the target_bit is unused
		// we use this bit for the FP check result for all (current x, u)
		x_flags |= 0b00000001;
#endif
	}else{ 
#ifdef HAS_TARGET
		// this kernel now uses reachability and the safe_bit is unused
		// we use this bit for the FP check result for all (current x, u)
		x_flags &= 0b11111101;
#endif	
#ifdef HAS_SAFE
		// this kernel now uses safety and the target_bit is unused
		// we use this bit for the FP check result for all (current x, u)
		x_flags &= 0b11111110;
#endif
	}

	/* writing the x-flags to the memory bag */
	((__global xu_bag_t*)XU_bags_local)[x_thread_idx].flags = x_flags;
}

/************************************************************************************************/
/************************************************************************************************/
/* KERNELS	: CHECK   																		    */
/************************************************************************************************/
/************************************************************************************************/
__kernel void check(
	__global char*			XU_bags_process, 	// XU Data Main Buffer pointer shared among all devices in the process - Will be availble for READ ONLY
	__global char*			XU_bags_local, 		// XU Data Sub-Buffer pointer, a window inside th main buffer - Will be availble for READ and WRITE
	__constant char*		RO_bag,				// A read-only shared data bag	
	__global int*			global_result
) {

	/* a local variable to collect results cooporatively with other colleagues */
	__local int	local_result[1];

	/* variables for flags and indicies */
	__private symbolic_t universal_idx_x = UNIVERSAL_INDEX_X;
	__private symbolic_t x_thread_idx;
	__private char x_flags;	
	__private int x_flags_as_int = 0x00;
	

	//barrier(CLK_GLOBAL_MEM_FENCE);			// wait for init on global mem

	/* initiate the local result */
	local_result[0] = 0x00;


	/**************************************************************************************************************************************************/
	barrier(CLK_LOCAL_MEM_FENCE);			// wait for init between all work-items in the group
	/**************************************************************************************************************************************************/

	/* compute the memory index taking care of any sub-buffering */
	x_thread_idx = (0 - GLOBAL_OFFSET_Y) + (universal_idx_x - GLOBAL_OFFSET_X)*PROCESS_WIDTH_Y;
	x_flags = ((__global xu_bag_t*)XU_bags_local)[x_thread_idx].flags;

	/* is it a reachability problem ? */
#ifdef HAS_TARGET
	// this kernel now uses reachability and the safe_bit is unused
	// we use this bit for the FP check result for all (current x, u)
	x_flags_as_int = (int)(x_flags & 0b00000010);
#endif	

	/* is it a safety problem ? */
#ifdef HAS_SAFE
	// this kernel now uses safety and the target_bit is unused
	// we use this bit for the FP check result for all (current x, u)
	x_flags_as_int = (int)(x_flags & 0b00000001);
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
	if (get_local_id(0) == 0 && local_result[0] != 0x00)
#ifdef PFACES_USE_MPI
		atomic_add(global_result, local_result[0]);
#else
		atomic_or(global_result, local_result[0]);
#endif
}

