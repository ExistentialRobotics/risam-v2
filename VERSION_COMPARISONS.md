# Version Comparisons

This file documents the experiments that were run to validate the equivalent performance of this new version of riSAM as compared to the [original implementation](https://github.com/rpl-cmu/risam). This equivalency is important as riSAM V2 does not strive to replicate the exact behaviors of the original implementation. To prove this equivalency we re-ran the experiments presented in the original riSAM paper and plot the results below. Across all of these experiments we found that the new implementation of riSAM achieves comparable performance to the original implementation.

For all of these experiments we run the two versions with the same parameters, which are the parameters presented in the ICRA 2023 paper.

## Outlier Threshold Experiment - INTEL
In this experiment we explored the affect of different proportions of outliers on riSAM using the INTEL dataset. See the paper for additional details on the experiment.

![Outlier Threshold Experiment INTEL](./media/outlier_thresh_intel.png)


## Outlier Threshold Experiment - CSAIL
In this experiment we explored the affect of different proportions of outliers on riSAM using the CSAIL dataset. See the paper for additional details on the experiment.

![Outlier Threshold Experiment CSAIL](./media/outlier_thresh_csail.png)


## Initialization Experiment
In this experiment we explored the affect of poor initialization on riSAM using synthetic datasets. See the paper for additional details on the experiment.

![Initialization Experiment](./media/initialization_exp.png)


## Timing Experiment
Finally we compare the runtimes of the two implementations of riSAM. We do so by plotting the iteration runtimes for a random sampling of the trials in the experiments above.

![Timing CSAIL 30% #0](./media/timing_v1v2_csail_30_0.png)
![Timing CSAIL 30% #8](./media/timing_v1v2_csail_30_8.png)
![Timing INTEL 30% #0](./media/timing_v1v2_intel_30_0.png)
![Timing INTEL 30% #5](./media/timing_v1v2_intel_30_5.png)
![Initialization rs=1deg #0](./media/timing_v1v2_noise_rs1.0_0.png)
![Initialization rs=1deg #13](./media/timing_v1v2_noise_rs1.0_13.png)
![Initialization rs=1deg #24](./media/timing_v1v2_noise_rs1.0_24.png)