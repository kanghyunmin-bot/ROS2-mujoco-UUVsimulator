# Frozen training feature ablation

Accuracy uses identical starts and saved run2 profiles; no regression data select these candidates.
Costs cover run_step only after excluding the first 100 physics steps per window.
Sensor publication and startup are excluded. These costs do not prove full-loop real-time compliance.

| Candidate | Objective | Depth RMSE 1/3/5/10 s (m) | Rates 10 s x/y/z (rad/s) | Contacts | P50/P99 step (ms) | Over fixed 0.5 ms |
| --- | ---: | --- | --- | ---: | --- | ---: |
| standard_6dof | 0.415062 | 0.014558/0.041919/0.061955/0.261881 | 0.206888/0.292411/0.213279 | 0 | 0.2761/0.4258 | 0.101% |
| instant_motor | 0.425882 | 0.014914/0.042559/0.063011/0.263683 | 0.211399/0.289080/0.216351 | 0 | 0.2752/0.4211 | 0.184% |
| inflow_prior | 0.369322 | 0.014373/0.039089/0.057428/0.184610 | 0.199666/0.275809/0.190973 | 0 | 0.2766/0.5740 | 5.737% |
| translation_damping_only | 91.935840 | 0.017892/0.041154/0.071023/0.228813 | 8.015188/1.709597/3.593646 | 0 | 0.2745/0.4261 | 0.154% |
| sealed_displacement | 0.415062 | 0.014558/0.041919/0.061955/0.261881 | 0.206888/0.292411/0.213279 | 0 | 0.2760/0.4314 | 0.196% |
| previous_dfki_fit | 0.152145 | 0.014673/0.050040/0.084223/0.174977 | 0.140753/0.209627/0.153468 | 0 | 0.2776/0.4394 | 0.182% |
| extra_registered_prior | 0.408991 | 0.014830/0.058980/0.085144/0.226495 | 0.206888/0.292411/0.213279 | 0 | 0.2801/0.4365 | 0.208% |

The inflow model uses an uncalibrated existing prior. The earlier DFKI fit is not a newly identified profile.
The external prior, if supplied, is copied unchanged and hashed; this tool does not validate its physical provenance.
Added mass stays zero where the supplied profiles set it to zero. Fully submerged geometry checks do not validate surface crossing.

The additional registered prior is the 18-case signed translation fit.
This isolated screen uses a 1 ms unpaced physics step and a 0.5 ms compute
limit. Of the seven recorded rows, six pass the P99 and strict over-budget
criteria. The lowest training objective within that subset belongs to
previous_dfki_fit. None of these rows certifies a paced end-to-end station.
The accuracy-only comparison and the shared-host initial screening remain
separate experiments. The raw record is in the calibration/cost1 directory.
