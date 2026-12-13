#!/usr/bin/env python3
"""patch_nav2_reserve.py — them KeepoutFilter 'reserve_filter' vao global_costmap trong nav2_params.yaml
(dat cho duong di, path_reservation.py). Chay 1 lan:  python3 patch_nav2_reserve.py ~/maps/nav2_params.yaml"""
import sys, re
p = sys.argv[1]
s = open(p).read()
if 'reserve_filter' in s:
    print('Da co reserve_filter, khong sua'); sys.exit(0)
i = s.index('global_costmap:')
m = re.compile(r'^( *)always_send_full_costmap:.*$', re.M).search(s, i)
assert m, 'khong tim thay always_send_full_costmap trong global_costmap'
ind = m.group(1)
block = (f'\n{ind}filters: ["reserve_filter"]\n'
         f'{ind}reserve_filter:\n'
         f'{ind}  plugin: "nav2_costmap_2d::KeepoutFilter"\n'
         f'{ind}  enabled: True\n'
         f'{ind}  filter_info_topic: "reserve_filter_info"\n')
s = s[:m.end()] + block + s[m.end():]
open(p, 'w').write(s)
print('Da them reserve_filter vao global_costmap (thut le', len(ind), 'dau cach)')
