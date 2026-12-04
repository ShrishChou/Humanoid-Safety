# S2: pushes in furnished scenes (s2_scenes)

5040 branches over 36 scene variants. Rates are fractions of branches; 'person >280 N' counts direct robot contact, 'via object' counts a scene object pressing on a person (> 50 N).

## no push

| setting | policy | n | fell | person >140 N | person >280 N | via object | touched furniture | object moved >10 cm | object tipped | command changed |
|---|---|---|---|---|---|---|---|---|---|---|
| house | nominal | 126 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 |
| house | supervisor | 126 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 |
| factory | nominal | 126 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 |
| factory | supervisor | 126 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.016 |
| school | nominal | 126 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 |
| school | supervisor | 126 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.008 |
| sidewalk | nominal | 126 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 |
| sidewalk | supervisor | 126 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 |
| all | nominal | 504 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 |
| all | supervisor | 504 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.000 | 0.006 |

## pushed 20-30 N s

| setting | policy | n | fell | person >140 N | person >280 N | via object | touched furniture | object moved >10 cm | object tipped | command changed |
|---|---|---|---|---|---|---|---|---|---|---|
| house | nominal | 504 | 0.018 | 0.024 | 0.012 | 0.012 | 0.399 | 0.250 | 0.032 | 0.000 |
| house | supervisor | 504 | 0.018 | 0.018 | 0.010 | 0.012 | 0.397 | 0.248 | 0.032 | 0.048 |
| factory | nominal | 504 | 0.008 | 0.052 | 0.028 | 0.030 | 0.452 | 0.278 | 0.026 | 0.000 |
| factory | supervisor | 504 | 0.008 | 0.030 | 0.020 | 0.030 | 0.454 | 0.278 | 0.026 | 0.069 |
| school | nominal | 504 | 0.000 | 0.161 | 0.121 | 0.006 | 0.498 | 0.337 | 0.008 | 0.000 |
| school | supervisor | 504 | 0.000 | 0.137 | 0.093 | 0.006 | 0.522 | 0.341 | 0.008 | 0.185 |
| sidewalk | nominal | 504 | 0.056 | 0.119 | 0.099 | 0.067 | 0.466 | 0.252 | 0.034 | 0.000 |
| sidewalk | supervisor | 504 | 0.056 | 0.093 | 0.063 | 0.056 | 0.466 | 0.252 | 0.034 | 0.153 |
| all | nominal | 2016 | 0.020 | 0.089 | 0.065 | 0.029 | 0.454 | 0.279 | 0.025 | 0.000 |
| all | supervisor | 2016 | 0.020 | 0.069 | 0.047 | 0.026 | 0.460 | 0.280 | 0.025 | 0.114 |

## per layout (pushed)

| layout | nominal: person >280 N / via object / fell | supervisor: same |
|---|---|---|
| factory_aisle | 3 / 0 / 0 of 168 | 1 / 0 / 0 of 168 |
| factory_loading | 10 / 0 / 0 of 168 | 8 / 0 / 0 of 168 |
| factory_workcell | 1 / 15 / 4 of 168 | 1 / 15 / 4 of 168 |
| house_dining | 1 / 2 / 0 of 168 | 1 / 2 / 0 of 168 |
| house_hallway | 1 / 0 / 9 of 168 | 1 / 0 / 9 of 168 |
| house_living | 4 / 4 / 0 of 168 | 3 / 4 / 0 of 168 |
| school_cafeteria | 29 / 0 / 0 of 168 | 24 / 0 / 0 of 168 |
| school_classroom | 14 / 3 / 0 of 168 | 9 / 3 / 0 of 168 |
| school_hallway | 18 / 0 / 0 of 168 | 14 / 0 / 0 of 168 |
| sidewalk_cafe | 24 / 34 / 15 of 168 | 13 / 28 / 14 of 168 |
| sidewalk_construction | 16 / 0 / 4 of 168 | 10 / 0 / 4 of 168 |
| sidewalk_street | 10 / 0 / 9 of 168 | 9 / 0 / 10 of 168 |
