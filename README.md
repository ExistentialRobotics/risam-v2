# Robust Inference
This package contains a number of algorithms to handle various robust SLAM scenarios. Its primary purpose however, is to house the first implementation of the robust incremental Smoothing and Mapping (riSAM) algorithm (see `risam/`). 

```
TODO risam bibtex
```

Note: The repo's original purpose was to investigate multi-hypothesis SLAM so there are some vestigial aspects to the repo from that purpose. This note is just to make that obvious when a reader comes across such langrage/code.

## Structure
* `experiments`: Contains implementations of prior works, interface for running the experiments published in the riSAM paper, and scripts for working with datasets.
* `risam`: Contains the implementation of the riSAM algorithm.
* `tests`: Contains unit tests for the various algorithms, classes, and utilities.
* `hypo_tracking` \[OLD\]: Implementation of a iSAM2 with hypothesis tracking. Essentially MH-iSAM2 without that algorithms efficiency improvements.
* `mmht` \[OLD\]: Max-Mixture Hypothesis tracking. Hypothesis tracking algorithm as implemented in `hypo_tracking` but adds all multi-hypothesis measurements as max-mixture factors to avoid the information loss from pruning in hypothesis tracking.



## Known issues / Building Notes
* When using Kimera-RPGO w/ gtsam v4.1.1+ you may get a `std::out_of_range` in `std::map` from `gtsam::GaussianBayesTree::optimize`
    * Similar Issues Reported with RTABMap (https://github.com/borglab/gtsam/issues/1092#issue-1126734835)
    * [Fix](https://github.com/borglab/gtsam/pull/1158) uncluded in GTSAM pre-release [4.2a7+](https://github.com/borglab/gtsam/releases/tag/4.2a7)
* Kimera-RPGO requires a number of gtsam compile time options to be set. See the Kimera-RPGO repo for details.
* In older gtsam releases there was bug with the robust cost function loss in GTSAM. For details see the [issue](https://github.com/borglab/gtsam/issues/1129)
    * [Fix](https://github.com/borglab/gtsam/pull/1161) included in GTSAM [4.2a8+](https://github.com/borglab/gtsam/releases/tag/4.2a8)

## Building Instructions (Validated as of Mar 2023)
* Version Summary (tested and confirmed with the following dependency versions)
    * GTSAM: Tag=4.2a8, exact hash=9902ccc0a4f62123e91f057babe3612a95c15c20
    * KimeraRPGO: exact hash=8c5e163ba38345ff583d87403ad53bf966c0221b
    * dcsam: exact hash=b7f62295eec201fb00ee6d1d828fa551ac1f4bd7
    * vertigo: exact hash=60dc8f7f92e61ce48a3d2e9f1af44187f9262990
* These should be checked out when the git submodules are initialized, but are included here for completeness

* GTSAM 
    * Download [GTSAM version 4.2a8](https://github.com/borglab/gtsam/releases/tag/4.2a8)
    * Setup compile time options [required by KimeraRPGO](https://github.com/MIT-SPARK/Kimera-RPGO)
    * Build and optionally install GTSAM (Scripts assume GTSAM python is installed in the active python environment)
* Clone riSAM and Submodules
    * [HTTPS]: `git clone --recurse-submodules https://github.com/rpl-cmu/risam.git`
    * [SSH]: `git clone --recurse-submodules git@github.com:rpl-cmu/risam.git`
* Link GTSAM
    * If you `install` GTSAM this should be automatic
    * If you are working with a local build of GTSAM set `GTSAM_DIR` and `GTSAM_INCLUDE_DIR` to the appropriate directories.
* Build riSAM and prior-works
    * `cd risam`
    * `mkdir build`
    * `cd build`
    * `cmake ..`
    * `make`

## Documentation
All directories relevant to the riSAM paper have their own readme for additional documentation I would suggest reading through those!