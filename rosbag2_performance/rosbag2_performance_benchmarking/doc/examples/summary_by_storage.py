# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Print the recorded percentage of a benchmark per storage plugin, cache and compression."""

import collections
import csv
import pathlib
import sys

results = pathlib.Path(sys.argv[1]) / 'results.csv'
totals = collections.defaultdict(lambda: [0, 0])
with open(results) as f:
    for row in csv.DictReader(f, delimiter=' '):
        key = (row['storage_id'], int(row['cache_size']), row['compression'] or 'none')
        totals[key][0] += int(row['total_produced'])
        totals[key][1] += int(row['total_recorded_count'])

print(f'{"storage":8} {"cache":>10} {"compression":12} {"recorded":>9}')
for (storage, cache, compression), (produced, recorded) in sorted(totals.items()):
    print(f'{storage:8} {cache:>10} {compression:12} {recorded / produced:>9.2%}')
