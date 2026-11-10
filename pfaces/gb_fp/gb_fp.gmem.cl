/*
* gb_fp.mem.cl
*
*  date    : 18.07.2018
*  author  : M. Khaled | Hybrid control systems @ Technical University of Munich, Germany
*  about   : an OpenCL kernel (optimized for memory) used to construct symbolic abstraction of
* 	         dynamical systems using [Growth Bound] and synthesis symbolic controllers using some
*			 fixed-point (FP) operations on the symbolic model constructed by over-approximating
*			 the reachabile sets (OARS).
* ***********************************************************************
*  The kernel manger will replace parameters enclosed by "@@" before compiling !
*/

// inform the included functions about memory efficient version
#define MEMORY_EFFICIENT

// pfaces-Including a parameters and some functions for the gb_fp
@pfaces-include:"gb_fp_utils.cl"

// pFaces-Including a KERNEL-Function: ABSTRACT	--- parallel algorithm in (X,U)
@pfaces-include:"gb_fp_abstract.cl"

// pFaces-Including a KERNEL-Function: SYNTHESIZE	--- parallel algorithm in (X,U)
@pfaces-include:"gb_fp_synthesize_xu.cl"

// pFaces-Including a KERNEL-Function: CHECK --- parallel algorithm in (X)
@pfaces-include:"gb_fp_check.cl"

// pFaces-Including a KERNEL-Function: RESET_FLAGS	--- parallel algorithm in (X,U)
@pfaces-include:"gb_fp_set_flags.cl"

// pFaces-Including a KERNEL-Function: EXPLORE_CONTROLS --- any number of worker threads is accepted
@pfaces-include:"gb_fp_explore_controls.cl"