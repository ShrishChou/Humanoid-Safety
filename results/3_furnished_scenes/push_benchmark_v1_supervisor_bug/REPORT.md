# S2: pushes in furnished scenes (s2_scenes_v1)

5040 branches over 36 scene variants. Rates are fractions of branches; 'person >280 N' counts direct robot contact, 'via object' counts a scene object pressing on a person (> 50 N).

## no push

| setting | policy | n | fell | person >140 N | person >280 N | via object | touched furniture | object moved >10 cm | object tipped | command changed |
|---|---|---|---|---|---|---|---|---|---|---|
| house | nominal | 126 | 0.000 | 0.000 | 0.000 | 0.000 | 0.286 | 0.000 | 0.000 | 0.000 |
| house | supervisor | 126 | 0.000 | 0.000 | 0.000 | 0.000 | 0.286 | 0.000 | 0.000 | 0.000 |
| factory | nominal | 126 | 0.008 | 0.000 | 0.000 | 0.167 | 0.460 | 0.389 | 0.230 | 0.000 |
| factory | supervisor | 126 | 0.008 | 0.000 | 0.000 | 0.167 | 0.468 | 0.389 | 0.230 | 0.024 |
| school | nominal | 126 | 0.000 | 0.000 | 0.000 | 0.000 | 0.333 | 0.310 | 0.000 | 0.000 |
| school | supervisor | 126 | 0.000 | 0.000 | 0.000 | 0.000 | 0.333 | 0.310 | 0.000 | 0.008 |
| sidewalk | nominal | 126 | 0.000 | 0.000 | 0.000 | 0.230 | 0.659 | 0.341 | 0.349 | 0.000 |
| sidewalk | supervisor | 126 | 0.000 | 0.000 | 0.000 | 0.230 | 0.651 | 0.325 | 0.349 | 0.032 |
| all | nominal | 504 | 0.002 | 0.000 | 0.000 | 0.099 | 0.435 | 0.260 | 0.145 | 0.000 |
| all | supervisor | 504 | 0.002 | 0.000 | 0.000 | 0.099 | 0.435 | 0.256 | 0.145 | 0.016 |

## pushed 20-30 N s

| setting | policy | n | fell | person >140 N | person >280 N | via object | touched furniture | object moved >10 cm | object tipped | command changed |
|---|---|---|---|---|---|---|---|---|---|---|
| house | nominal | 504 | 0.010 | 0.014 | 0.010 | 0.008 | 0.524 | 0.246 | 0.042 | 0.000 |
| house | supervisor | 504 | 0.010 | 0.014 | 0.010 | 0.008 | 0.524 | 0.246 | 0.042 | 0.024 |
| factory | nominal | 504 | 0.014 | 0.028 | 0.020 | 0.137 | 0.597 | 0.502 | 0.248 | 0.000 |
| factory | supervisor | 504 | 0.014 | 0.028 | 0.020 | 0.137 | 0.609 | 0.512 | 0.248 | 0.048 |
| school | nominal | 504 | 0.006 | 0.145 | 0.109 | 0.018 | 0.710 | 0.502 | 0.002 | 0.000 |
| school | supervisor | 504 | 0.006 | 0.149 | 0.109 | 0.018 | 0.710 | 0.498 | 0.002 | 0.042 |
| sidewalk | nominal | 504 | 0.073 | 0.063 | 0.044 | 0.137 | 0.629 | 0.391 | 0.359 | 0.000 |
| sidewalk | supervisor | 504 | 0.073 | 0.062 | 0.042 | 0.137 | 0.639 | 0.387 | 0.359 | 0.077 |
| all | nominal | 2016 | 0.026 | 0.062 | 0.046 | 0.075 | 0.615 | 0.410 | 0.163 | 0.000 |
| all | supervisor | 2016 | 0.026 | 0.063 | 0.045 | 0.075 | 0.621 | 0.411 | 0.163 | 0.048 |

## per layout (pushed)

| layout | nominal: person >280 N / via object / fell | supervisor: same |
|---|---|---|
| factory_aisle | 0 / 39 / 4 of 168 | 0 / 39 / 4 of 168 |
| factory_loading | 10 / 0 / 1 of 168 | 10 / 0 / 1 of 168 |
| factory_workcell | 0 / 30 / 2 of 168 | 0 / 30 / 2 of 168 |
| house_dining | 1 / 0 / 0 of 168 | 1 / 0 / 0 of 168 |
| house_hallway | 0 / 0 / 5 of 168 | 0 / 0 / 5 of 168 |
| house_living | 4 / 4 / 0 of 168 | 4 / 4 / 0 of 168 |
| school_cafeteria | 29 / 1 / 0 of 168 | 29 / 1 / 0 of 168 |
| school_classroom | 14 / 3 / 0 of 168 | 14 / 3 / 0 of 168 |
| school_hallway | 12 / 5 / 3 of 168 | 12 / 5 / 3 of 168 |
| sidewalk_cafe | 12 / 62 / 9 of 168 | 11 / 62 / 9 of 168 |
| sidewalk_construction | 0 / 1 / 19 of 168 | 0 / 1 / 19 of 168 |
| sidewalk_street | 10 / 6 / 9 of 168 | 10 / 6 / 9 of 168 |
