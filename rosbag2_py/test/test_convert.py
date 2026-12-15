# Copyright 2021 Amazon.com, Inc. or its affiliates. All Rights Reserved.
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

import os
from pathlib import Path

import pytest

from rosbag2_py import bag_rewrite, ConverterOptions, SequentialReader, StorageOptions
from rosbag2_test_common import TESTED_STORAGE_IDS

RESOURCES_PATH = Path(os.environ['ROSBAG2_PY_TEST_RESOURCES_DIR'])


def test_no_toplevel_key(tmpdir):
    output_options_path = tmpdir / 'no_toplevel_key.yml'
    output_options_content = '[{key: value}]'
    with output_options_path.open('w') as f:
        f.write(output_options_content)
    with pytest.raises(RuntimeError):
        bag_rewrite([], '', str(output_options_path))


def test_output_bags_not_a_list(tmpdir):
    output_options_path = tmpdir / 'not_a_list.yml'
    output_options_content = '{output_bags: {key: value}}'
    with output_options_path.open('w') as f:
        f.write(output_options_content)
    with pytest.raises(RuntimeError):
        bag_rewrite([], '', str(output_options_path))


@pytest.mark.parametrize('storage_id', TESTED_STORAGE_IDS)
def test_basic_convert(tmpdir, storage_id):
    # This test is just to test that the rosbag2_py wrapper parses input
    # It is not a comprehensive test of bag_rewrite.
    bag_a_path = RESOURCES_PATH / storage_id / 'convert_a'
    bag_b_path = RESOURCES_PATH / storage_id / 'convert_b'
    output_uri_1 = tmpdir / storage_id / 'converted_1'
    output_uri_2 = tmpdir / storage_id / 'converted_2'
    input_options = [
        StorageOptions(uri=str(bag_a_path)),
        StorageOptions(uri=str(bag_b_path)),
    ]
    output_options_path = tmpdir / 'simple_convert.yml'
    output_options_content = f"""
output_bags:
- uri: {output_uri_1}
  storage_id: {storage_id}
  topics: [a_empty]
- uri: {output_uri_2}
  storage_id: {storage_id}
  exclude: ".*empty.*"
"""
    with output_options_path.open('w') as f:
        f.write(output_options_content)
    bag_rewrite(input_options, '', str(output_options_path))
    assert output_uri_1.exists()
    assert output_uri_1.isdir()
    assert (output_uri_1 / 'metadata.yaml').exists()

    assert output_uri_2.exists()
    assert output_uri_2.isdir()
    assert (output_uri_2 / 'metadata.yaml').exists()


@pytest.mark.parametrize('storage_id', TESTED_STORAGE_IDS)
def test_input_options_yaml_parsing(tmpdir, storage_id):
    """Test that input options can be loaded from YAML file."""
    bag_a_path = RESOURCES_PATH / storage_id / 'convert_a'
    bag_b_path = RESOURCES_PATH / storage_id / 'convert_b'

    # Write input options YAML
    input_options_path = tmpdir / 'input_options.yml'
    input_options_content = f"""
input_bags:
- uri: {bag_a_path}
  storage_id: {storage_id}
- uri: {bag_b_path}
  storage_id: {storage_id}
"""
    with input_options_path.open('w') as f:
        f.write(input_options_content)

    # Write output YAML
    output_uri = tmpdir / storage_id / 'converted_from_input_yaml'
    output_options_path = tmpdir / 'out.yml'
    output_options_content = f"""
output_bags:
- uri: {output_uri}
  storage_id: {storage_id}
  all_topics: true
  all_services: true
"""
    with output_options_path.open('w') as f:
        f.write(output_options_content)

    # Call bag_rewrite with input config file (empty input_options vector)
    bag_rewrite([], str(input_options_path), str(output_options_path))

    assert output_uri.exists()
    assert os.path.isdir(output_uri)
    assert (output_uri / 'metadata.yaml').exists()


def test_input_options_yaml_missing_uri(tmpdir):
    """Test that missing URI in input YAML raises error."""
    input_options_path = tmpdir / 'bad_input.yml'
    input_options_content = """
input_bags:
- storage_id: mcap
"""
    with input_options_path.open('w') as f:
        f.write(input_options_content)

    output_options_path = tmpdir / 'out.yml'
    output_options_content = """
output_bags:
- uri: /tmp/test
  storage_id: mcap
  all_topics: true
"""
    with output_options_path.open('w') as f:
        f.write(output_options_content)

    with pytest.raises(RuntimeError,
                       match="Input bag StorageOptions must specify a non-empty 'uri'."):
        bag_rewrite([], str(input_options_path), str(output_options_path))


def test_both_input_sources_provided(tmpdir):
    """Test that providing both input_options and input_config_file raises error."""
    bag_path = RESOURCES_PATH / TESTED_STORAGE_IDS[0] / 'convert_a'
    input_options = [StorageOptions(uri=str(bag_path))]

    input_config_path = tmpdir / 'input.yml'
    with input_config_path.open('w') as f:
        f.write('input_bags: []')

    output_options_path = tmpdir / 'out.yml'
    with output_options_path.open('w') as f:
        f.write('output_bags: []')

    with pytest.raises(RuntimeError, match='Exactly one input source must be provided.*'):
        bag_rewrite(input_options, str(input_config_path), str(output_options_path))


@pytest.mark.parametrize('storage_id', TESTED_STORAGE_IDS)
@pytest.mark.parametrize('include_yaml_uri', [False, True])
@pytest.mark.parametrize('input_from_yaml', [False, True])
def test_output_uri_override(tmp_path, storage_id, include_yaml_uri, input_from_yaml):
    input_uri = RESOURCES_PATH / storage_id / 'convert_a'
    yaml_uri = tmp_path / 'yaml_destination'
    output_options_path = tmp_path / 'output.yaml'
    output_options_content = f"""
output_bags:
- storage_id: {storage_id}
  all_topics: true
"""
    if include_yaml_uri:
        output_options_content += f'  uri: {yaml_uri}\n'
    output_options_path.write_text(output_options_content)
    input_options = [StorageOptions(uri=str(input_uri))]
    input_config_file = ''
    if input_from_yaml:
        input_config_path = tmp_path / 'input.yaml'
        input_config_path.write_text(f'input_bags:\n- uri: {input_uri}\n')
        input_options = []
        input_config_file = str(input_config_path)

    def read_messages(uri):
        reader = SequentialReader()
        reader.open(StorageOptions(uri=str(uri)), ConverterOptions())
        messages = []
        while reader.has_next():
            messages.append(reader.read_next_ext())
        return messages

    expected_messages = read_messages(input_uri)
    assert expected_messages
    for output_name in ['first converted bag', 'second converted bag']:
        output_uri = tmp_path / output_name
        bag_rewrite(
            input_options, input_config_file, str(output_options_path),
            output_uri=str(output_uri))

        assert (output_uri / 'metadata.yaml').is_file()
        assert read_messages(output_uri) == expected_messages
        assert not yaml_uri.exists()
        assert output_options_path.read_text() == output_options_content


@pytest.mark.parametrize('output_count', [0, 2])
def test_output_uri_override_requires_one_output(tmp_path, output_count):
    output_uri = tmp_path / 'override_destination'
    yaml_uris = [tmp_path / f'output_{i}' for i in range(output_count)]
    output_options_path = tmp_path / 'output.yaml'
    if output_count == 0:
        output_options_content = 'output_bags: []\n'
    else:
        output_options_content = 'output_bags:\n' + ''.join(
            f'- uri: {uri}\n  all_topics: true\n' for uri in yaml_uris)
    output_options_path.write_text(output_options_content)

    # A missing input proves the override is validated before opening a reader.
    input_options = [StorageOptions(uri=str(tmp_path / 'missing_input'))]
    with pytest.raises(RuntimeError, match="exactly one entry in 'output_bags'"):
        bag_rewrite(input_options, '', str(output_options_path), output_uri=str(output_uri))

    assert not output_uri.exists()
    assert all(not uri.exists() for uri in yaml_uris)


def _write_output_config(tmpdir, storage_id, name):
    output_uri = tmpdir / storage_id / name
    output_options_path = tmpdir / f'{name}.yml'
    with output_options_path.open('w') as f:
        f.write(f"""
output_bags:
- uri: {output_uri}
  storage_id: {storage_id}
  all_topics: true
""")
    return output_uri, output_options_path


@pytest.mark.parametrize('storage_id', TESTED_STORAGE_IDS)
def test_omitted_input_arguments(tmpdir, storage_id):
    """The input source that is not used can be omitted, as the docstring says."""
    bag_a_path = RESOURCES_PATH / storage_id / 'convert_a'

    output_uri, output_options_path = _write_output_config(tmpdir, storage_id, 'from_options')
    bag_rewrite(
        [StorageOptions(uri=str(bag_a_path), storage_id=storage_id)],
        output_config_file=str(output_options_path))
    assert (output_uri / 'metadata.yaml').exists()

    input_options_path = tmpdir / 'input.yml'
    with input_options_path.open('w') as f:
        f.write(f"""
input_bags:
- uri: {bag_a_path}
  storage_id: {storage_id}
""")
    output_uri, output_options_path = _write_output_config(tmpdir, storage_id, 'from_yaml')
    bag_rewrite(
        input_config_file=str(input_options_path),
        output_config_file=str(output_options_path))
    assert (output_uri / 'metadata.yaml').exists()


def test_missing_output_config_file():
    with pytest.raises(RuntimeError, match='output_config_file'):
        bag_rewrite([StorageOptions(uri='does_not_matter')])
