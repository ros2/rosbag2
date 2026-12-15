Writing a compression plugin
============================

Compression formats are `pluginlib <https://github.com/ros/pluginlib>`_
plugins.
A format is a pair of classes with the same name:

* a compressor, derived from ``rosbag2_compression::BaseCompressorInterface``;
* a decompressor, derived from ``rosbag2_compression::BaseDecompressorInterface``.

Each class implements both modes: a whole file (``compress_uri`` and
``decompress_uri``) and one message (``compress_serialized_bag_message`` and
``decompress_serialized_bag_message``).

This page builds a ``gz`` format with `zlib <https://zlib.net/>`_.
It is a complete example, not a format to use instead of ``zstd``.

1. Create the package in a new workspace:

   .. code-block:: console

      $ mkdir -p ~/compression_ws/src
      $ cd ~/compression_ws/src
      $ ros2 pkg create my_compression_plugin --build-type ament_cmake --dependencies pluginlib rosbag2_compression rosbag2_storage

2. Save the plugin as ``my_compression_plugin/src/gz_compression.cpp``:

   .. code-block:: cpp
      :caption: my_compression_plugin/src/gz_compression.cpp

      #include <zlib.h>

      #include <cstdint>
      #include <cstring>
      #include <fstream>
      #include <stdexcept>
      #include <string>
      #include <vector>

      #include "rcutils/types/uint8_array.h"
      #include "rosbag2_compression/base_compressor_interface.hpp"
      #include "rosbag2_compression/base_decompressor_interface.hpp"
      #include "rosbag2_storage/ros_helper.hpp"
      #include "rosbag2_storage/serialized_bag_message.hpp"

      namespace my_compression_plugin
      {

      // The identifier is the name of the format and the extension of compressed files.
      constexpr char kIdentifier[] = "gz";

      class GzCompressor : public rosbag2_compression::BaseCompressorInterface
      {
      public:
        std::string compress_uri(const std::string & uri) override
        {
          const std::string compressed_uri = uri + "." + kIdentifier;
          std::ifstream input(uri, std::ios::binary);
          gzFile output = gzopen(compressed_uri.c_str(), "wb");
          if (!input || output == nullptr) {
            throw std::runtime_error("Cannot compress " + uri);
          }
          std::vector<char> buffer(1 << 16);
          while (input.read(buffer.data(), buffer.size()) || input.gcount() > 0) {
            gzwrite(output, buffer.data(), static_cast<unsigned>(input.gcount()));
          }
          gzclose(output);
          return compressed_uri;
        }

        void compress_serialized_bag_message(
          const rosbag2_storage::SerializedBagMessage * bag_message,
          rosbag2_storage::SerializedBagMessage * compressed_message) override
        {
          // Store the original size first: the decompressor needs it.
          const auto & data = *bag_message->serialized_data;
          const uint64_t original_size = data.buffer_length;
          uLongf compressed_size = compressBound(data.buffer_length);
          compressed_message->serialized_data =
            rosbag2_storage::make_empty_serialized_message(sizeof(original_size) + compressed_size);
          auto * output = compressed_message->serialized_data->buffer;
          std::memcpy(output, &original_size, sizeof(original_size));
          if (compress(output + sizeof(original_size), &compressed_size,
            data.buffer, data.buffer_length) != Z_OK)
          {
            throw std::runtime_error("Cannot compress a message");
          }
          compressed_message->serialized_data->buffer_length =
            sizeof(original_size) + compressed_size;
        }

        std::string get_compression_identifier() const override
        {
          return kIdentifier;
        }
      };

      class GzDecompressor : public rosbag2_compression::BaseDecompressorInterface
      {
      public:
        std::string decompress_uri(const std::string & uri) override
        {
          // Remove the ".gz" extension.
          const std::string decompressed_uri = uri.substr(0, uri.size() - 3);
          gzFile input = gzopen(uri.c_str(), "rb");
          std::ofstream output(decompressed_uri, std::ios::binary);
          if (input == nullptr || !output) {
            throw std::runtime_error("Cannot decompress " + uri);
          }
          std::vector<char> buffer(1 << 16);
          int read = 0;
          while ((read = gzread(input, buffer.data(), static_cast<unsigned>(buffer.size()))) > 0) {
            output.write(buffer.data(), read);
          }
          gzclose(input);
          return decompressed_uri;
        }

        void decompress_serialized_bag_message(
          rosbag2_storage::SerializedBagMessage * bag_message) override
        {
          auto & data = *bag_message->serialized_data;
          uint64_t original_size = 0;
          std::memcpy(&original_size, data.buffer, sizeof(original_size));
          std::vector<uint8_t> decompressed(original_size);
          uLongf decompressed_size = original_size;
          if (uncompress(decompressed.data(), &decompressed_size,
            data.buffer + sizeof(original_size), data.buffer_length - sizeof(original_size)) != Z_OK)
          {
            throw std::runtime_error("Cannot decompress a message");
          }
          if (rcutils_uint8_array_resize(&data, original_size) != RCUTILS_RET_OK) {
            throw std::runtime_error("Cannot resize a message");
          }
          std::memcpy(data.buffer, decompressed.data(), original_size);
          data.buffer_length = original_size;
        }

        std::string get_decompression_identifier() const override
        {
          return kIdentifier;
        }
      };

      }  // namespace my_compression_plugin

      #include "pluginlib/class_list_macros.hpp"
      PLUGINLIB_EXPORT_CLASS(
        my_compression_plugin::GzCompressor, rosbag2_compression::BaseCompressorInterface)
      PLUGINLIB_EXPORT_CLASS(
        my_compression_plugin::GzDecompressor, rosbag2_compression::BaseDecompressorInterface)

   For a message, the compressor writes the original size before the
   compressed data, because zlib needs it to decompress.

3. Describe both classes in ``my_compression_plugin/plugins.xml``.
   They must have the same ``name``, which is the value of
   ``--compression-format``:

   .. code-block:: xml
      :caption: my_compression_plugin/plugins.xml

      <library path="my_compression_plugin">
        <class name="gz" type="my_compression_plugin::GzCompressor"
               base_class_type="rosbag2_compression::BaseCompressorInterface">
          <description>gzip compression with zlib</description>
        </class>
        <class name="gz" type="my_compression_plugin::GzDecompressor"
               base_class_type="rosbag2_compression::BaseDecompressorInterface">
          <description>gzip decompression with zlib</description>
        </class>
      </library>

4. In ``my_compression_plugin/CMakeLists.txt``, add these lines before
   ``ament_package()``.
   The description file is exported for the ``rosbag2_compression`` package,
   which is where rosbag2 looks for compression plugins:

   .. code-block:: cmake
      :caption: my_compression_plugin/CMakeLists.txt (part 1)

      find_package(ZLIB REQUIRED)

      add_library(my_compression_plugin SHARED src/gz_compression.cpp)
      target_link_libraries(my_compression_plugin
        pluginlib::pluginlib
        rosbag2_compression::rosbag2_compression
        rosbag2_storage::rosbag2_storage
        ZLIB::ZLIB)

      install(TARGETS my_compression_plugin
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin)

      pluginlib_export_plugin_description_file(rosbag2_compression plugins.xml)

5. Build the workspace and source it:

   .. code-block:: console

      $ cd ~/compression_ws
      $ colcon build
      $ source install/setup.bash

6. The new format is now one of the choices of ``--compression-format``:

   .. code-block:: console

      $ ros2 bag record -h | grep -- '--compression-format {'
                             [--compression-format {gz,zstd}]
        --compression-format {gz,zstd}

7. Record with it, in a terminal where the camera of :doc:`tutorials` is
   publishing:

   .. code-block:: console

      $ ros2 bag record -o burgers_gz --topics /image --compression-mode file --compression-format gz

   Stop it with ``Ctrl+C``.
   The bag has a ``.mcap.gz`` file, which is a normal gzip file:

   .. code-block:: console

      $ ls burgers_gz
      0_burgers_gz_2026_12_15-16_27_21.mcap.gz  metadata.yaml
      $ ros2 bag play burgers_gz

   ``ros2 bag play`` uses the ``gz`` decompressor to read it.
   The message mode works the same way, with ``--compression-mode message``.
