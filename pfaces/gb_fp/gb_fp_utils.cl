/* Always-changing random value: can be used for seeds or to stop caching from the compiler-side */
#define RANDOM_VALUE @@RANDOM_VALUE@@

/* Half-precision is a feature allowed by some GPUs - make sure to check for its support first.*/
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

/* those are the used data types to represent flat (flattened dimensional), symbolic (multi dimensional integers) and concrete (real) values */
#define concrete_t @@CONCRETE_DATA_TYPE@@
#define symbolic_t @@SYMBOLIC_DATA_TYPE@@
#define flat_t FLAT_TYPE

/* the sampling period TAU used to solve the ODE in case we use an ODE solver */
#define SAMPLING_PERIOD @@SAMPLING_PERIOD@@

/* the dimensions of the state space and input space */
#define ssDim @@SSDIM@@
#define isDim @@ISDIM@@

/* the bounds and quantization parameters for the state/input spaces : can be useful 
 * to some cases that need to do custom calculations of the growth bound */
#define SS_LB_LIST @@SS_LB@@
#define SS_UB_LIST @@SS_UB@@
#define SS_ETA_LIST @@SS_ETA@@
#define SS_ERR_LIST @@SS_ERR@@
#define IS_LB_LIST @@IS_LB@@
#define IS_UB_LIST @@IS_UB@@
#define IS_ETA_LIST @@IS_ETA@@
#define IS_ERR_LIST @@IS_ERR@@

/* some flags to instruct the OpenCL compiler */
@@DEFINE_USE_DOUBLE_PRECISION@@

/* indicators for whether we use ODE solvers ior not + whether to use code only or not*/
@@DEFINE_USE_ODE_SOLVER_POST@@
@@DEFINE_CODE_ONLY_SOLVER_POST@@
@@DEFINE_USE_ODE_SOLVER_RADIUS@@
@@DEFINE_CODE_ONLY_SOLVER_RADIUS@@

/* indicators for whether this is a reachability problem of a safety problem */
@@DEFINE_HAS_TARGET@@
#define TARGET_COUNT @@TARGET_COUNT@@
@@DEFINE_HAS_SAFE@@
#define SAFE_COUNT @@SAFE_COUNT@@
@@DEFINE_HAS_AVOID@@
#define AVOID_COUNT @@AVOID_COUNT@@

#ifdef HAS_TARGET
	#ifdef HAS_SAFE
		#error "This kernel works either for safety specification or reachability specification not both at the same time"
	#endif
#endif

#ifndef HAS_TARGET
	#ifndef HAS_SAFE
		#error "This kernel works either for safety specification or reachability specification. You need to specify one (i.e., a target set or a safe set)."
	#endif
#endif

#include "pfaces.cl"

/* include any extra include file */
@@EXTRA_INCLUDE@@

/* define whether we need to call an after-OARS-callback function: if needed, the following will be replaced with: #define HAS_AFTER_OARS_CALLBACK*/
@@DEFINE_HAS_AFTER_OARS_CALLBACK@@

/* defines for dynamic sets used during the online-mode */
@@MAX_NUM_DYNAMIC_TARGETS@@
@@MAX_NUM_DYNAMIC_SAFES@@
@@MAX_NUM_DYNAMIC_AVOIDS@@

/* the dynamics post function used by the ODE solver */
/* do we use half-floats as base ? */
#ifdef USE_HALF_FLOATS
inline void post_dynamics(concrete_t* xxold, const concrete_t* xold, const concrete_t* uold) {
	float xx[ssDim], x[ssDim], u[isDim];
	@@POST_DYNAMICS_INIT_CODE@@
	for (int i = 0; i < ssDim; i++) x[i] = vload_half(0, &xold[i]);
	for (int i = 0; i < isDim; i++) u[i] = vload_half(0, &uold[i]);
#else
inline void post_dynamics(concrete_t* xx, const concrete_t* x, const concrete_t* u) {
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
/* do we use half-floats as base ? */
#ifdef USE_HALF_FLOATS
inline void radius_dynamics(concrete_t* rrold, const concrete_t* rold, const concrete_t* uold) {	
	float rr[ssDim], r[ssDim], u[isDim];
	@@RADIUS_DYNAMICS_INIT_CODE@@
	for (int i = 0; i < ssDim; i++) r[i] = vload_half(0, &rold[i]);
	for (int i = 0; i < isDim; i++) u[i] = vload_half(0, &uold[i]);
#else
inline void radius_dynamics(concrete_t* rr, const concrete_t* r, const concrete_t* u) {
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

/* Include the RUNG-KUTTA SOLVER*/
#include "rk4ode.cl"

/* in case this is a reachability problem */
#ifdef HAS_TARGET
inline char is_target(const concrete_t* x) {
	const concrete_t target[TARGET_COUNT][ssDim][2] = { @@TARGET_DATA@@};
	/* nova2scots 2026-12-01: x is a target state if it lies in ANY of the target sets (the stock loop returned 0 as
	   soon as x was outside one of them, i.e. it asked for ALL: with the two arms' targets in one specification
	   (robot-id state, as on the Frankas) no state was a target and nothing was synthesized) */
	for (unsigned int k = 0; k < TARGET_COUNT; k++) {
		char inside = 1;
		for (unsigned int i = 0; i < ssDim; i++) {
			if (x[i]<target[k][i][0] || x[i]>target[k][i][1]) {
				inside = 0;
				break;
			}
		}
		if (inside) return 1;
	}
	return 0;
}
#endif

/* in case this is a safety problem */
#ifdef HAS_SAFE
inline char is_safe(const concrete_t* x) {
	const concrete_t safe[SAFE_COUNT][ssDim][2] = { @@SAFE_DATA@@};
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
inline char is_avoid(const concrete_t* x) {
	const concrete_t avoid[AVOID_COUNT][ssDim][2] = { @@AVOID_DATA@@};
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


/* gets the initial value for the flags in xu_bags */
inline char get_xu_initial_flags(const concrete_t* x, const symbolic_t*	universal_idx_u) {
	
  /* initialize flags : all off*/
	char flags = 0x00;

	/* is reachability problem ?: set target-bit in the flags if this (x,u) has x in target set */
#ifdef HAS_TARGET
	char x_in_target = is_target(x);
	if(x_in_target)
		flags |= 0x81; /*was: 0b10000001*/
	else
		flags &= 0x7E; /*was: 0b01111110*/
#endif

	/* is safety problem ?: set safe-bit in the flags if this (x,u) has x in target set */
#ifdef HAS_SAFE
	char x_in_safe = is_safe(x);
	if(x_in_safe)
		flags |= 0x82; /*was: 0b10000010*/
	else
		flags &= 0x7D; /*was: 0b01111101*/
#endif

	// am i the leader of the group (x,:) ?
	if(*universal_idx_u == 0){ 
		/* is reachability problem ? */
#ifdef HAS_SAFE
		if(x_in_safe)
			flags |= 0x10; /*was: 0b00010000*/ /* set isPi- = 1*/
#endif
		/* is safety problem ? */
#ifdef HAS_TARGET
		if(x_in_target)
			flags |= 0x10; /*was: 0b00010000*/ /* set isPi- = 1*/
#endif
	}

	/* oh, if this (x,u) has x to be avoided, neglect all flags and set it as avoid 0x04 */
#ifdef HAS_AVOID
	char x_in_avoid = is_avoid(x);
	if(x_in_avoid)
		flags = 0x04; /*was: 0b00000100*/
#endif

  return flags;
}

/* checks if a state x is inside any of the provided list of sets */
inline bool is_x_in_any_set(const concrete_t x[ssDim], __constant concrete_t sets[][ssDim][2], const unsigned int num_elements) {
  for (unsigned int set_idx = 0; set_idx < num_elements; set_idx++) {
    bool belongs_to_this_set = true;
    for (unsigned int ss_dim_idx = 0; ss_dim_idx < ssDim; ss_dim_idx++) {
      const concrete_t set_lb = sets[set_idx][ss_dim_idx][0];
      const concrete_t set_ub = sets[set_idx][ss_dim_idx][1];
			if (x[ss_dim_idx] < set_lb || x[ss_dim_idx] > set_ub) {
				belongs_to_this_set = false;
			}      
    }
		if (belongs_to_this_set) {
			return true;
    }
  }
  return false;
}


/* the bag that holds information for abstraction and synthesis */
typedef struct __attribute__((packed)) xu_bags {
#ifndef MEMORY_EFFICIENT
	/* OARS as lower-bound and upper-bound of a hyper-rectangle */
	concrete_t  cnc_dest_states_lb[ssDim];          /* lower-bound of the hyper-rectangle */
	concrete_t  cnc_dest_states_ub[ssDim];          /* upper-bound of the hyper-rectangle */
#endif
	char	flags;		/*	multi-purpose 8-bits flags:		 GENERAL:	| is_Z(k) | is_PiZ+ | is_Z(k-1) | is_PiZ- | +/- | isX_A | isX_S | isX_T | */
						      /*								REACHABILITY:                                                                     | FPchk | is_C  | */
						      /*								      SAFETY:                                                                             | FPchk | */
#ifdef PFACES_USE_MPI
	symbolic_t num_req_posts;
	uint posts_req_resp[MAX_POSTS_COUNT/(sizeof(uint) * 8)];
#endif
} xu_bags_t;

/* a memory bag used for constant memory (RO: Read Only)*/
typedef struct __attribute__((packed)) ro_bag {
	flat_t		grid_base_x[FLAT_TYPE_SIZE];
	flat_t		grid_base_u[FLAT_TYPE_SIZE];
  flat_t    first_cell_in_dim[ssDim][FLAT_TYPE_SIZE];
} ro_bag_t;

/* a memory bag used for constant memory dynamic_sets */
typedef struct __attribute__((packed)) dynamic_sets {
  unsigned int num_target_sets;                               // Actual number of safe sets
  unsigned int num_safe_sets;                                 // Actual number of safe sets
  unsigned int num_avoid_sets;                                // Actual number of avoid sets
  concrete_t target_sets[MAX_NUM_DYNAMIC_TARGETS][ssDim][2];  // Target set of hyper-rectangles with actual data of size := num_target_sets x ssDim x 2
  concrete_t safe_sets[MAX_NUM_DYNAMIC_SAFES][ssDim][2];      // Safe set of hyper-rectangles with actual data of size := num_safe_sets x ssDim x 2  
  concrete_t avoid_sets[MAX_NUM_DYNAMIC_AVOIDS][ssDim][2];    // Obstacle set of hyper-rectangles with actual data of size := num_avoid_sets x ssDim x 2
} dynamic_sets_t;
