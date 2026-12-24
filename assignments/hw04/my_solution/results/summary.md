| Method | Seed | Initial eval return | Final eval return | Train time (s) | Eval time (s) |
| --- | --- | --- | --- | --- | --- |
| REINFORCE | 0 | 2.9 ± 12.1 | 104.9 ± 6.9 | 80.9 | 3.6 |
| REINFORCE | 1 | 3.4 ± 11.6 | 89.8 ± 5.5 | 80.4 | 3.2 |
| REINFORCE | 2 | 2.7 ± 11.9 | 109.1 ± 8.6 | 77.6 | 3.1 |
| REINFORCE + baseline | 0 | 2.9 ± 12.1 | 105.0 ± 7.4 | 85.3 | 3.2 |
| REINFORCE + baseline | 1 | 3.4 ± 11.6 | 97.2 ± 13.8 | 81.0 | 3.2 |
| REINFORCE + baseline | 2 | 2.7 ± 11.9 | 176.9 ± 12.0 | 80.6 | 3.1 |

Values are mean ± sample std over ten evaluation episodes.

| Method | Initial, across seeds | Final, across seeds | Mean train time (s) |
| --- | --- | --- | --- |
| REINFORCE | 3.0 ± 0.4 | 101.3 ± 10.1 | 79.6 |
| REINFORCE + baseline | 3.0 ± 0.4 | 126.4 ± 43.9 | 82.3 |

Values are mean ± sample std of the three seed-level means.

Total: training 486 s, evaluation 19 s.
