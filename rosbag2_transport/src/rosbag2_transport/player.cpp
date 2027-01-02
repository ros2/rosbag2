// Copyright 2018, Bosch Software Innovations GmbH.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <exception>
#include <functional>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
#include <thread>

#include "keyboard_handler/keyboard_handler_base.hpp"
#include "rcl/graph.h"

#include "rclcpp/duration.hpp"
#include "rclcpp/expand_topic_or_service_name.hpp"
#include "rclcpp/generic_client.hpp"
#include "rclcpp/generic_publisher.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rclcpp/service.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/timer.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp_action/create_generic_client.hpp"
#include "rcpputils/thread_safety_annotations.hpp"
#include "rcpputils/unique_lock.hpp"
#include "rcutils/logging_macros.h"
#include "rcutils/time.h"
#include "rmw/rmw.h"

#include "rosbag2_cpp/action_utils.hpp"
#include "rosbag2_cpp/bag_events.hpp"
#include "rosbag2_cpp/clocks/sim_time_player_clock.hpp"
#include "rosbag2_cpp/clocks/time_controller_clock.hpp"
#include "rosbag2_cpp/reader.hpp"
#include "rosbag2_cpp/service_utils.hpp"

#include "rosbag2_storage/storage_filter.hpp"
#include "rosbag2_storage/qos.hpp"
#include "rosbag2_storage/topic_metadata.hpp"
#include "rosbag2_transport/config_options_from_node_params.hpp"
#include "rosbag2_transport/player.hpp"
#include "rosbag2_transport/player_action_client.hpp"
#include "rosbag2_transport/player_service_client.hpp"
#include "rosbag2_transport/player_progress_bar.hpp"
#include "rosbag2_transport/reader_writer_factory.hpp"
#include "rosbag2_transport/readers_manager.hpp"

#include "logging.hpp"
#include "locked_priority_queue.hpp"
#include "service_msgs/msg/service_event_info.hpp"

namespace
{
/**
 * Determine which QoS to offer for a topic.
 * The priority of the profile selected is:
 *   1. The override specified in play_options (if one exists for the topic).
 *   2. A profile automatically adapted to the recorded QoS profiles of publishers on the topic.
 *
 * \param topic_name The full name of the topic, with namespace (ex. /arm/joint_status).
 * \param topic_qos_profile_overrides A map of topic to QoS profile overrides.
 * @return The QoS profile to be used for subscribing.
 */
rclcpp::QoS publisher_qos_for_topic(
  const rosbag2_storage::TopicMetadata & topic,
  const std::unordered_map<std::string, rclcpp::QoS> & topic_qos_profile_overrides,
  const rclcpp::Logger & logger)
{
  using rosbag2_storage::Rosbag2QoS;
  auto qos_it = topic_qos_profile_overrides.find(topic.name);
  if (qos_it != topic_qos_profile_overrides.end()) {
    RCLCPP_INFO_STREAM(
      logger,
      "Overriding QoS profile for topic " << topic.name);
    return Rosbag2QoS{qos_it->second};
  } else if (topic.offered_qos_profiles.empty()) {
    return Rosbag2QoS{};
  }

  return Rosbag2QoS::adapt_offer_to_recorded_offers(
    topic.name,
    rosbag2_storage::from_rclcpp_qos_vector(topic.offered_qos_profiles));
}
}  // namespace

namespace rosbag2_transport
{
constexpr Player::callback_handle_t Player::invalid_callback_handle;

class PlayerImpl
{
public:
  using callback_handle_t = Player::callback_handle_t;
  using play_msg_callback_t = Player::play_msg_callback_t;
  using reader_storage_options_pair_t = Player::reader_storage_options_pair_t;
  using PlayerStatus = PlayerProgressBar::PlayerStatus;

  PlayerImpl(
    Player * owner,
    std::vector<reader_storage_options_pair_t> && readers_with_options,
    std::shared_ptr<KeyboardHandler> keyboard_handler,
    const rosbag2_transport::PlayOptions & play_options);

  virtual ~PlayerImpl();

  bool play();

  /// \brief Unpause if in pause mode, stop playback and exit from play.
  void stop();

  // Playback control interface
  /// Pause the flow of time for playback.
  virtual void pause();

  /// Start the flow of time for playback.
  virtual void resume();

  /// Pause if time running, resume if paused.
  void toggle_paused();

  /// Return whether the playback is currently paused.
  bool is_paused() const;

  /// \brief Getter method for starting time of the playback.
  /// \return Returns timestamp of the first message in nanoseconds.
  rcutils_time_point_value_t get_starting_time() const;

  /// \brief Getter method for playback duration
  /// \return Returns duration of the playback in nanoseconds.
  rcutils_duration_value_t get_playback_duration() const;

  /// Return current playback rate.
  double get_rate() const;

  /// \brief Set the playback rate.
  /// \return false if an invalid value was provided (<= 0).
  bool set_rate(double);

  /// \brief Playing next message from queue when in pause.
  /// \details This is blocking call and it will wait until next available message will be
  /// published or rclcpp context shut down.
  /// \note If internal player queue is starving and storage has not been completely loaded,
  /// this method will wait until new element will be pushed to the queue.
  /// \return true if player in pause mode and successfully played next message, otherwise false.
  virtual bool play_next();

  /// \brief Burst the next \p num_messages messages from the queue when paused.
  /// \param num_messages The number of messages to burst from the queue. Specifying zero means no
  /// limit (i.e. burst the entire bag).
  /// \details This call will play the next \p num_messages from the queue in burst mode. The
  /// timing of the messages is ignored.
  /// \note If internal player queue is starving and storage has not been completely loaded,
  /// this method will wait until new element will be pushed to the queue.
  /// \return The number of messages that was played.
  virtual size_t burst(const size_t num_messages);

  /// \brief Advance player to the message with closest timestamp >= time_point.
  /// \details This is blocking call and it will wait until current message will be published
  /// and message queue will be refilled.
  /// If time_point is before the beginning of the bag, then playback time will be set to the
  /// beginning of the bag.
  /// If time_point is after the end of the bag, playback time will be set to the end of the bag,
  /// which will then end playback, or if loop is enabled then will start playing at the beginning
  /// of the next loop.
  /// \param time_point Time point in ROS playback timeline.
  void seek(rcutils_time_point_value_t time_point);

  /// Move playback to the given time. Unlike seek(), also usable by the player itself while it
  /// follows /clock.
  void seek_playback(rcutils_time_point_value_t time_point);

  /// \brief Adding callable object as handler for pre-callback on play message.
  /// \param callback Callable which will be called before next message will be published.
  /// \note In case of registering multiple callbacks later-registered callbacks will be called
  /// first.
  /// \return Returns newly created callback handle if callback was successfully added,
  /// otherwise returns invalid_callback_handle.
  callback_handle_t add_on_play_message_pre_callback(const play_msg_callback_t & callback);

  /// \brief Adding callable object as handler for post-callback on play message.
  /// \param callback Callable which will be called after next message will be published.
  /// \note In case of registering multiple callbacks later-registered callbacks will be called
  /// first.
  /// \return Returns newly created callback handle if callback was successfully added,
  /// otherwise returns invalid_callback_handle.
  callback_handle_t add_on_play_message_post_callback(const play_msg_callback_t & callback);

  /// \brief Delete pre or post on play message callback from internal player lists.
  /// \param handle Callback's handle returned from #add_on_play_message_pre_callback or
  /// #add_on_play_message_post_callback
  void delete_on_play_message_callback(const callback_handle_t & handle);

  /// Wait until sent service requests will receive responses from service servers.
  /// \note The player node shall be spun in the executor in a parallel thread to be able to wait
  /// for responses.
  /// \param service_name - Name of the service or service event from what to wait responses.
  /// \note if service_name is empty the function will wait until all service requests sent to all
  /// service servers will finish. Timeout in this cases will be used for each service name.
  /// \param timeout - Timeout in fraction of seconds to wait for.
  /// \return true if service requests successfully finished, otherwise false.
  bool wait_for_sent_service_requests_to_finish(
    const std::string & service_name,
    std::chrono::duration<double> timeout = std::chrono::seconds(5));

  /// \brief Getter for publishers corresponding to each topic
  /// \return Hashtable representing topic to publisher map excluding inner clock_publisher
  std::unordered_map<std::string, std::shared_ptr<rclcpp::GenericPublisher>> get_publishers();

  /// \brief Getter for clients corresponding to services
  /// \return Hashtable representing service name to client map
  std::unordered_map<std::string, std::shared_ptr<rclcpp::GenericClient>> get_service_clients();

  /// \brief Getter for clients corresponding to actions
  /// \return Hashtable representing action name to client map
  std::unordered_map<std::string, std::shared_ptr<rclcpp_action::GenericClient>>
  get_action_clients();

  /// \brief Check if goal id is in processing.
  /// \return true if goal id is in processing, otherwise false.
  bool
  goal_handle_in_process(std::string action_name, const rclcpp_action::GoalUUID & goal_id);

  /// \brief Getter for inner clock_publisher
  /// \return Shared pointer to the inner clock_publisher
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr get_clock_publisher();

  /// \brief Waits on the condition variable until first message will be taken from read queue
  /// @param timeout Maximum time in the fraction of seconds to wait for player to start.
  /// If timeout is negative, the wait_for_playback_to_start will be a blocking call.
  /// @return true if playback successfully started during timeout, otherwise false.
  bool wait_for_playback_to_start(std::chrono::duration<double> timeout = std::chrono::seconds(-1));

  /// \brief Waits on the condition variable until the play thread finishes.
  /// @param timeout Maximum time in the fraction of seconds to wait for player to finish.
  /// If timeout is negative, the wait_for_playback_to_finish will be a blocking call.
  /// @return true if playback finished during timeout, otherwise false.
  bool wait_for_playback_to_finish(
    std::chrono::duration<double> timeout = std::chrono::seconds(-1));

  /// \brief Getter for the number of registered on_play_msg_pre_callbacks
  /// \return Number of registered on_play_msg_pre_callbacks
  size_t get_number_of_registered_on_play_msg_pre_callbacks();

  /// \brief Getter for the number of registered on_play_msg_post_callbacks
  /// \return Number of registered on_play_msg_post_callbacks
  size_t get_number_of_registered_on_play_msg_post_callbacks();

  /// \brief Getter for the currently stored storage options
  /// \return Copy of the currently stored storage options
  std::vector<rosbag2_storage::StorageOptions> get_all_storage_options();

  /// \brief Getter for the currently stored play options
  /// \return Copy of the currently stored play options
  const rosbag2_transport::PlayOptions & get_play_options();

protected:
  struct play_msg_callback_data
  {
    callback_handle_t handle;
    play_msg_callback_t callback;
  };

  std::mutex on_play_msg_callbacks_mutex_;
  std::forward_list<play_msg_callback_data> on_play_msg_pre_callbacks_;
  std::forward_list<play_msg_callback_data> on_play_msg_post_callbacks_;

  void run_play_msg_pre_callbacks(rosbag2_storage::SerializedBagMessageSharedPtr message);
  void run_play_msg_post_callbacks(rosbag2_storage::SerializedBagMessageSharedPtr message);

  class PlayerPublisher final
  {
public:
    explicit PlayerPublisher(
      std::shared_ptr<rclcpp::GenericPublisher> pub,
      bool disable_loan_message)
    : publisher_(std::move(pub))
    {
      using std::placeholders::_1;
      if (disable_loan_message || !publisher_->can_loan_messages()) {
        publish_func_ = std::bind(&rclcpp::GenericPublisher::publish, publisher_, _1);
      } else {
        publish_func_ = std::bind(&rclcpp::GenericPublisher::publish_as_loaned_msg, publisher_, _1);
      }
    }

    ~PlayerPublisher() = default;

    void publish(const rclcpp::SerializedMessage & message)
    {
      publish_func_(message);
    }

    std::shared_ptr<rclcpp::GenericPublisher> generic_publisher()
    {
      return publisher_;
    }

private:
    std::shared_ptr<rclcpp::GenericPublisher> publisher_;
    std::function<void(const rclcpp::SerializedMessage &)> publish_func_;
  };

  bool is_ready_to_play_from_queue_{false};
  std::mutex ready_to_play_from_queue_mutex_;
  std::condition_variable ready_to_play_from_queue_cv_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_publisher_;
  using PlayerPublisherSharedPtr = std::shared_ptr<PlayerPublisher>;
  using PlayerServiceClientSharedPtr = std::shared_ptr<PlayerServiceClient>;
  using PlayerActionClientSharedPtr = std::shared_ptr<PlayerActionClient>;
  std::unordered_map<std::string, PlayerPublisherSharedPtr> publishers_;
  std::unordered_map<std::string, PlayerServiceClientSharedPtr> service_clients_;
  std::unordered_map<std::string, PlayerActionClientSharedPtr> action_clients_;

private:
  rosbag2_storage::SerializedBagMessageSharedPtr take_next_message_from_queue();
  void load_storage_content();

  /// \brief Returns true if storage_loading_future_ hasn't been launched or successfully finished
  bool is_storage_completely_loaded() const;
  void enqueue_up_to_boundary(size_t boundary, size_t message_queue_size);

  void wait_for_filled_queue() const;
  void play_messages_from_queue();
  /// \brief Build the storage filter resulting from the topic, service and action filtering
  /// play options.
  rosbag2_storage::StorageFilter build_storage_filter() const;
  /// \brief Resolve which of the topics selected by the play options can actually be played,
  /// dealing with topics whose messages the readers cannot deliver in the local rmw
  /// serialization format: throw if such a topic was requested by name in the play options,
  /// otherwise record it in undecodable_*_to_exclude_ and warn. Throws as well if no playable
  /// topic remains selected.
  void resolve_playable_topics();
  void prepare_publishers();
  bool publish_message(rosbag2_storage::SerializedBagMessageSharedPtr message);
  bool publish_message_by_player_publisher(
    PlayerPublisherSharedPtr & player_publisher,
    rosbag2_storage::SerializedBagMessageSharedPtr & message);
  bool publish_message_by_player_service_client(
    PlayerServiceClientSharedPtr & service_client,
    rosbag2_storage::SerializedBagMessageSharedPtr & message);
  bool publish_message_by_play_action_client(
    PlayerActionClientSharedPtr & action_client,
    rosbag2_cpp::ActionInterfaceType action_interface_type,
    rosbag2_storage::SerializedBagMessageSharedPtr & message);
  static callback_handle_t get_new_on_play_msg_callback_handle();
  void add_key_callback(
    KeyboardHandler::KeyCode key,
    const std::function<void()> & cb,
    const std::string & op_name);
  void add_keyboard_callbacks();
  void create_control_services();
  void configure_play_until_timestamp();
  bool shall_stop_at_timestamp(const rcutils_time_point_value_t & msg_timestamp) const;
  rcutils_time_point_value_t get_message_order_timestamp(
    const rosbag2_storage::SerializedBagMessageSharedPtr & message) const;

  /// Return true, after logging a warning, if a playback control has to be ignored because the
  /// time comes from /clock.
  bool ignored_when_following_clock(const char * request) const;

  void check_sim_time_options() const;

  static constexpr double read_ahead_lower_bound_percentage_ = 0.9;
  static const std::chrono::milliseconds queue_read_wait_period_;
  std::atomic_bool cancel_wait_for_next_message_{false};
  std::atomic_bool stop_playback_{false};

  std::unique_ptr<ReadersManager> readers_;

  void publish_clock_update();
  void publish_clock_update(const rclcpp::Time & time);

  /// \brief Helper wrapper function to set a service response as success.
  template<typename ResponseT>
  void set_service_success(
    ResponseT & response,
    int32_t return_code = kServiceReturnCodeSuccess) const
  {
    response->return_code = return_code;
    response->error_string.clear();
  }

  /// \brief Helper wrapper function to set a service response as error.
  template<typename ResponseT>
  void set_service_error(
    ResponseT & response, const std::string & error_string,
    int32_t error_code = kServiceReturnCodeError) const
  {
    response->return_code = error_code;
    response->error_string = error_string;
  }

  Player * owner_;
  rosbag2_transport::PlayOptions play_options_;
  /// Topics excluded from playback, in addition to the exclusions in play_options_, because
  /// their messages cannot be decoded; filled by resolve_playable_topics() and merged into the
  /// storage filter by build_storage_filter(), grouped by the filter list they belong in.
  std::vector<std::string> undecodable_topics_to_exclude_;
  std::vector<std::string> undecodable_service_events_to_exclude_;
  std::vector<std::string> undecodable_action_interfaces_to_exclude_;
  static constexpr const char * kDefaultReadSplitTopicName = "events/read_split";
  rcutils_time_point_value_t play_until_timestamp_ = -1;
  LockedPriorityQueue<rosbag2_storage::SerializedBagMessageSharedPtr> message_queue_;
  using BagMessageComparator =
    LockedPriorityQueue<rosbag2_storage::SerializedBagMessageSharedPtr>::Comparator;
  mutable std::future<void> storage_loading_future_;
  std::atomic_bool load_storage_content_{true};
  std::unordered_map<std::string, rclcpp::QoS> topic_qos_profile_overrides_;
  std::unique_ptr<rosbag2_cpp::PlayerClock> clock_;
  // Used to throttle log messages while ROS time is not advancing.
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  // Set when ROS time jumps backwards while playing against /clock. The handler comes after the
  // flag it writes to, so that it is destroyed first.
  std::atomic_bool clock_jumped_back_{false};
  rclcpp::JumpHandler::SharedPtr clock_jump_handler_;
  std::shared_ptr<rclcpp::TimerBase> clock_publish_timer_;
  std::mutex main_play_loop_mutex_;
  bool skip_message_in_main_play_loop_ RCPPUTILS_TSA_GUARDED_BY(main_play_loop_mutex_) = false;
  std::mutex is_in_playback_mutex_;
  std::atomic_bool is_in_playback_ RCPPUTILS_TSA_GUARDED_BY(is_in_playback_mutex_) = false;
  std::thread playback_thread_;
  std::condition_variable is_in_playback_cv_;

  // Request to play next
  std::atomic_bool play_next_{false};
  // Whether we're done trying to play next
  std::atomic_bool finished_play_next_{false};
  std::mutex finished_play_next_mutex_;
  std::condition_variable finished_play_next_cv_;
  // Whether we successfully played next
  std::atomic_bool play_next_result_{false};

  rcutils_time_point_value_t starting_time_ = 0;
  rcutils_duration_value_t playback_duration_ = 0;

  // control services
  rclcpp::Service<rosbag2_interfaces::srv::Pause>::SharedPtr srv_pause_;
  rclcpp::Service<rosbag2_interfaces::srv::Resume>::SharedPtr srv_resume_;
  rclcpp::Service<rosbag2_interfaces::srv::TogglePaused>::SharedPtr srv_toggle_paused_;
  rclcpp::Service<rosbag2_interfaces::srv::IsPaused>::SharedPtr srv_is_paused_;
  rclcpp::Service<rosbag2_interfaces::srv::GetRate>::SharedPtr srv_get_rate_;
  rclcpp::Service<rosbag2_interfaces::srv::SetRate>::SharedPtr srv_set_rate_;
  rclcpp::Service<rosbag2_interfaces::srv::Play>::SharedPtr srv_play_;
  rclcpp::Service<rosbag2_interfaces::srv::PlayNext>::SharedPtr srv_play_next_;
  rclcpp::Service<rosbag2_interfaces::srv::Burst>::SharedPtr srv_burst_;
  rclcpp::Service<rosbag2_interfaces::srv::Seek>::SharedPtr srv_seek_;
  rclcpp::Service<rosbag2_interfaces::srv::Stop>::SharedPtr srv_stop_;

  rclcpp::Publisher<rosbag2_interfaces::msg::ReadSplitEvent>::SharedPtr split_event_pub_;

  // defaults
  std::shared_ptr<KeyboardHandler> keyboard_handler_;
  std::vector<KeyboardHandler::callback_handle_t> keyboard_callbacks_;

  std::shared_ptr<PlayerServiceClientManager> player_service_client_manager_;

  std::unique_ptr<PlayerProgressBar> progress_bar_;

  static constexpr int32_t kServiceReturnCodeSuccess = 0;
  static constexpr int32_t kServiceReturnCodeError = 1;

  static BagMessageComparator get_bag_message_comparator(const MessageOrder & order);

  /// Comparator for SerializedBagMessageSharedPtr to order chronologically by recv_timestamp.
  static inline const struct
  {
    bool operator()(
      const rosbag2_storage::SerializedBagMessageSharedPtr & l,
      const rosbag2_storage::SerializedBagMessageSharedPtr & r) const
    {
      return l->recv_timestamp > r->recv_timestamp;  // Smaller timestamp comes first
    }
  } bag_message_chronological_recv_timestamp_comparator;

  /// Comparator for SerializedBagMessageSharedPtr to order chronologically by send_timestamp.
  static inline const struct
  {
    bool operator()(
      const rosbag2_storage::SerializedBagMessageSharedPtr & l,
      const rosbag2_storage::SerializedBagMessageSharedPtr & r) const
    {
      return l->send_timestamp > r->send_timestamp;  // Smaller timestamp comes first
    }
  } bag_message_chronological_send_timestamp_comparator;
};

PlayerImpl::BagMessageComparator PlayerImpl::get_bag_message_comparator(const MessageOrder & order)
{
  switch (order) {
    case MessageOrder::RECEIVED_TIMESTAMP:
      return bag_message_chronological_recv_timestamp_comparator;
    case MessageOrder::SENT_TIMESTAMP:
      return bag_message_chronological_send_timestamp_comparator;
    default:
      throw std::runtime_error(
        "unknown MessageOrder: " +
        std::to_string(static_cast<std::underlying_type_t<MessageOrder>>(order)));
  }
}

PlayerImpl::PlayerImpl(
  Player * owner,
  std::vector<reader_storage_options_pair_t> && readers_with_options,
  std::shared_ptr<KeyboardHandler> keyboard_handler,
  const rosbag2_transport::PlayOptions & play_options)
: readers_(std::make_unique<ReadersManager>(std::move(readers_with_options))),
  owner_(owner),
  play_options_(play_options),
  message_queue_(get_bag_message_comparator(play_options_.message_order)),
  keyboard_handler_(std::move(keyboard_handler)),
  player_service_client_manager_(std::make_shared<PlayerServiceClientManager>())
{
  if (play_options_.read_ahead_queue_size < 1) {
    throw std::invalid_argument("read_ahead_queue_size must be at least 1");
  }

  if (play_options_.use_sim_time) {
    check_sim_time_options();
    // The bag may contain /clock, replaying it would fight the real source for control of time.
    play_options_.exclude_topics_to_filter.push_back("/clock");
    // Makes the node's clock follow /clock from here on. The player must not depend on the
    // node's own use_sim_time setting, because simulation launch files often enable it globally.
    const auto result = owner_->set_parameter(rclcpp::Parameter("use_sim_time", true));
    if (!result.successful) {
      throw std::runtime_error("Failed to enable use_sim_time: " + result.reason);
    }
  }

  for (auto & topic : play_options_.topics_to_filter) {
    topic = rclcpp::expand_topic_or_service_name(
      topic, owner_->get_name(),
      owner_->get_namespace(), false);
  }

  for (auto & exclude_topic : play_options_.exclude_topics_to_filter) {
    exclude_topic = rclcpp::expand_topic_or_service_name(
      exclude_topic, owner_->get_name(),
      owner_->get_namespace(), false);
  }

  for (auto & service_event_topic : play_options_.services_to_filter) {
    service_event_topic = rclcpp::expand_topic_or_service_name(
      service_event_topic, owner_->get_name(),
      owner_->get_namespace(), false);
  }

  for (auto & exclude_service_event_topic : play_options_.exclude_services_to_filter) {
    exclude_service_event_topic = rclcpp::expand_topic_or_service_name(
      exclude_service_event_topic, owner_->get_name(),
      owner_->get_namespace(), false);
  }

  for (auto & action_topic : play_options_.actions_to_filter) {
    action_topic = rclcpp::expand_topic_or_service_name(
      action_topic, owner_->get_name(),
      owner_->get_namespace(), false);
  }

  for (auto & exclude_action_topic : play_options_.exclude_actions_to_filter) {
    exclude_action_topic = rclcpp::expand_topic_or_service_name(
      exclude_action_topic, owner_->get_name(),
      owner_->get_namespace(), false);
  }

  // Resolve the playable topics as early as possible, in particular before the progress bar
  // is constructed, so that refusing to play does not produce any UI output and the warning
  // about topics excluded from playback is not swallowed by the progress bar.
  resolve_playable_topics();

  starting_time_ = readers_->get_earliest_timestamp();
  const rcutils_time_point_value_t ending_time = readers_->get_latest_timestamp();
  // If a non-default (positive) starting time offset is provided in PlayOptions,
  // then add the offset to the starting time obtained from reader metadata
  if (play_options_.start_offset < 0) {
    RCLCPP_WARN_STREAM(
      owner_->get_logger(),
      "Invalid start offset value: " <<
        RCUTILS_NS_TO_S(static_cast<double>(play_options_.start_offset)) <<
        ". Negative start offset ignored.");
  } else {
    starting_time_ += play_options_.start_offset;
  }

  playback_duration_ = ending_time - starting_time_;

  progress_bar_ = std::make_unique<PlayerProgressBar>(
    std::cout, starting_time_, ending_time,
    play_options.progress_bar_update_rate,
    play_options.progress_bar_separation_lines);

  if (play_options_.use_sim_time) {
    clock_ = std::make_unique<rosbag2_cpp::SimTimePlayerClock>(owner_->get_clock());
    rcl_jump_threshold_t threshold{};  // A zero forward threshold leaves forward jumps out.
    threshold.min_backward.nanoseconds = -1;
    clock_jump_handler_ = clock_->create_jump_callback(
      nullptr,
      [this](const rcl_time_jump_t & jump) {
        if (jump.delta.nanoseconds < 0) {
          clock_jumped_back_ = true;
        }
      },
      threshold);
  } else {
    clock_ = std::make_unique<rosbag2_cpp::TimeControllerClock>(
      starting_time_, std::chrono::steady_clock::now,
      std::chrono::milliseconds{100}, play_options_.start_paused);
  }
  set_rate(play_options_.rate);

  // Expand topic names for overriding QoS profiles
  for (const auto & [topic_name, qos] : play_options_.topic_qos_profile_overrides) {
    auto expanded_topic_name =
      rclcpp::expand_topic_or_service_name(topic_name,
                                           owner_->get_name(),
                                           owner_->get_namespace(),
                                           false);
    topic_qos_profile_overrides_.emplace(expanded_topic_name, qos);
  }
  prepare_publishers();
  configure_play_until_timestamp();

  create_control_services();
  add_keyboard_callbacks();
  progress_bar_->print_help_str();
  progress_bar_->update(PlayerStatus::STOPPED);
}

void PlayerImpl::check_sim_time_options() const
{
  // Time is owned by /clock in this mode, so refuse the options that need the player to own it
  // instead of silently ignoring them.
  if (play_options_.rate != 1.0) {
    throw std::invalid_argument("rate must be 1.0 when use_sim_time is set");
  }
  if (play_options_.start_paused) {
    throw std::invalid_argument("start_paused cannot be used when use_sim_time is set");
  }
  if (play_options_.loop) {
    throw std::invalid_argument("loop cannot be used when use_sim_time is set");
  }
  if (play_options_.clock_publish_frequency > 0.0 || play_options_.clock_publish_on_topic_publish) {
    throw std::invalid_argument(
            "publishing /clock cannot be combined with use_sim_time, which follows /clock");
  }
  if (play_options_.message_order != MessageOrder::RECEIVED_TIMESTAMP) {
    throw std::invalid_argument(
            "message_order must be RECEIVED_TIMESTAMP when use_sim_time is set");
  }
}

bool PlayerImpl::ignored_when_following_clock(const char * request) const
{
  if (!play_options_.use_sim_time) {
    return false;
  }
  RCLCPP_WARN_STREAM(
    owner_->get_logger(),
    "Ignoring request to " << request << ", time comes from /clock when use_sim_time is set.");
  return true;
}

PlayerImpl::~PlayerImpl()
{
  // Remove callbacks from keyboard_handler_ to prevent race conditions.
  // Note: keyboard_handler handles locks between removing & executing callbacks
  if (keyboard_handler_) {
    for (auto cb_handle : keyboard_callbacks_) {
      keyboard_handler_->delete_key_press_callback(cb_handle);
    }
  }

  // Force to stop playback to avoid hangout in case of unexpected exception or when smart
  // pointer to the player object goes out of scope
  stop();

  if (playback_thread_.joinable()) {
    playback_thread_.join();
  }
  progress_bar_->update(clock_->is_paused() ? PlayerStatus::PAUSED : PlayerStatus::RUNNING);
}

const std::chrono::milliseconds
PlayerImpl::queue_read_wait_period_ = std::chrono::milliseconds(100);

bool PlayerImpl::is_storage_completely_loaded() const
{
  if (storage_loading_future_.valid() &&
    storage_loading_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
  {
    storage_loading_future_.get();
  }
  return !storage_loading_future_.valid();
}

bool PlayerImpl::play()
{
  rcpputils::unique_lock<std::mutex> is_in_playback_lk(is_in_playback_mutex_);
  if (is_in_playback_.exchange(true)) {
    RCLCPP_WARN_STREAM(
      owner_->get_logger(),
      "Trying to play() while in playback, dismissing request.");
    progress_bar_->update(clock_->is_paused() ? PlayerStatus::PAUSED : PlayerStatus::RUNNING);
    return false;
  }
  is_in_playback_cv_.notify_all();

  // May need to join the previous thread if we are calling play() a second time
  if (playback_thread_.joinable()) {
    playback_thread_.join();
  }
  stop_playback_ = false;

  rclcpp::Duration delay(0, 0);
  if (play_options_.delay >= rclcpp::Duration(0, 0)) {
    delay = play_options_.delay;
  } else {
    RCLCPP_WARN_STREAM(
      owner_->get_logger(),
      "Invalid delay value: " << play_options_.delay.nanoseconds() << ". Delay is disabled.");
  }

  RCLCPP_INFO_STREAM(owner_->get_logger(), "Playback until timestamp: " << play_until_timestamp_);

  playback_thread_ = std::thread(
    [&, delay]() {
      try {
        if (delay > rclcpp::Duration(0, 0)) {
          RCLCPP_INFO_STREAM(owner_->get_logger(), "Sleep " << delay.nanoseconds() << " ns");
          progress_bar_->update(PlayerStatus::DELAYED);
          std::chrono::nanoseconds delay_duration(delay.nanoseconds());
          std::this_thread::sleep_for(delay_duration);
        }
        do {
          {
            // By locking main_play_loop_mutex_ we make sure that seek(time_point) will not be
            // called during cleaning message queue and loading storage in next iteration of play
            // loop. i.e. in case when play_options_.loop = true
            std::lock_guard<std::mutex> main_play_loop_lk(main_play_loop_mutex_);
            load_storage_content_ = false;
            if (storage_loading_future_.valid()) {storage_loading_future_.get();}
            message_queue_.purge();
            {
              std::lock_guard<std::mutex> lk(ready_to_play_from_queue_mutex_);
              is_ready_to_play_from_queue_ = false;
              ready_to_play_from_queue_cv_.notify_all();
            }
            readers_->seek(starting_time_);
            progress_bar_->update(clock_->is_paused() ?
                                  PlayerStatus::PAUSED : PlayerStatus::RUNNING);

            load_storage_content_ = true;
            storage_loading_future_ = std::async(
              std::launch::async, [this]() {
                load_storage_content();
              });
            wait_for_filled_queue();

            if (clock_publish_timer_ != nullptr) {
              clock_publish_timer_->reset();
            }
            clock_->jump(starting_time_);
          }
          play_messages_from_queue();
        } while (rclcpp::ok() && !stop_playback_ && play_options_.loop);
      } catch (const std::exception & e) {
        RCLCPP_ERROR(owner_->get_logger(), "Failed to play: %s", e.what());
      }

      if (clock_publish_timer_ != nullptr) {
        clock_publish_timer_->cancel();
      }

      progress_bar_->update(clock_->is_paused() ? PlayerStatus::PAUSED : PlayerStatus::RUNNING);

      // Wait for all published messages to be acknowledged.
      if (play_options_.wait_acked_timeout >= 0) {
        std::chrono::milliseconds timeout(play_options_.wait_acked_timeout);
        if (timeout == std::chrono::milliseconds(0)) {
          timeout = std::chrono::milliseconds(-1);
        }
        for (auto & [topic, pub] : publishers_) {
          try {
            if (!pub->generic_publisher()->wait_for_all_acked(timeout)) {
              RCLCPP_ERROR(
                owner_->get_logger(),
                "Timed out while waiting for all published messages to be acknowledged for topic "
                "%s", topic.c_str());
            }
          } catch (std::exception & e) {
            RCLCPP_ERROR(
              owner_->get_logger(),
              "Exception occurred while waiting for all published messages to be acknowledged for "
              "topic %s : %s", topic.c_str(), e.what());
          }
        }
      }

      {
        rcpputils::unique_lock<std::mutex> is_in_playback_lk(is_in_playback_mutex_);
        is_in_playback_ = false;

        // Stop loading storage content, wait until loading thread will be finished,
        // purge message queue.
        load_storage_content_ = false;
        if (storage_loading_future_.valid()) {storage_loading_future_.get();}
        message_queue_.purge();

        std::lock_guard<std::mutex> lk(ready_to_play_from_queue_mutex_);
        is_ready_to_play_from_queue_ = false;
        ready_to_play_from_queue_cv_.notify_all();
      }
      is_in_playback_cv_.notify_all();

      // If we get here and still have/just got a play next request, make sure to notify play_next()
      // After that, requests will be automatically rejected since is_in_playback_ becomes false
      if (play_next_.exchange(false)) {
        std::lock_guard<std::mutex> lk(finished_play_next_mutex_);
        finished_play_next_ = true;
        play_next_result_ = false;
        finished_play_next_cv_.notify_all();
      }
      progress_bar_->update(clock_->is_paused() ? PlayerStatus::PAUSED : PlayerStatus::RUNNING);
    });
  return true;
}

bool PlayerImpl::wait_for_playback_to_finish(std::chrono::duration<double> timeout)
{
  rcpputils::unique_lock<std::mutex> is_in_playback_lk(is_in_playback_mutex_);
  if (timeout.count() < 0) {
    is_in_playback_cv_.wait(is_in_playback_lk, [this] {return !is_in_playback_.load();});
    return true;
  } else {
    return is_in_playback_cv_.wait_for(
      is_in_playback_lk,
      timeout, [this] {return !is_in_playback_.load();});
  }
}

void PlayerImpl::stop()
{
  rcpputils::unique_lock<std::mutex> is_in_playback_lk(is_in_playback_mutex_);
  if (is_in_playback_) {
    RCLCPP_INFO_STREAM(owner_->get_logger(), "Stopping playback.");
    stop_playback_ = true;
    // Temporary stop playback in play_messages_from_queue() and block play_next() and seek() or
    // wait until those operations will be finished with stop_playback_ = true;
    {
      std::lock_guard<std::mutex> main_play_loop_lk(main_play_loop_mutex_);
      // resume playback if it was in pause and waiting on clock in play_messages_from_queue()
      skip_message_in_main_play_loop_ = true;
      cancel_wait_for_next_message_ = true;
    }

    // If in pause mode, or following /clock which may have stalled, we need to wake up the clock
    // to let playback thread finish
    if (clock_->is_paused() || play_options_.use_sim_time) {
      // Wake up the clock in case it's in a sleep_until(time) call
      clock_->wakeup();
    }
    // Note: Don't clean up message queue here. It will be cleaned up automatically at the end of
    // playback thread.

    progress_bar_->update(PlayerStatus::STOPPED);

    // Wait for playback thread to finish. Make sure that we have unlocked
    // is_in_playback_mutex_, otherwise playback_thread_ will wait forever at the end
    is_in_playback_lk.unlock();
    wait_for_playback_to_finish(std::chrono::seconds(-1));
  } else {
    RCLCPP_DEBUG_STREAM(owner_->get_logger(),
      "Trying to stop when playback is not running. Dismissing stop request.");
  }
}

void PlayerImpl::pause()
{
  if (ignored_when_following_clock("pause")) {
    return;
  }
  clock_->pause();
  RCLCPP_INFO_STREAM(owner_->get_logger(), "Pausing play.");
  progress_bar_->update(PlayerStatus::PAUSED);
}

void PlayerImpl::resume()
{
  if (ignored_when_following_clock("resume")) {
    return;
  }
  clock_->resume();
  RCLCPP_INFO_STREAM(owner_->get_logger(), "Resuming play.");
  progress_bar_->update(PlayerStatus::RUNNING);
}

void PlayerImpl::toggle_paused()
{
  // Note: Use upper level public API from owner class to facilitate unit tests
  owner_->is_paused() ? owner_->resume() : owner_->pause();
  progress_bar_->update(owner_->is_paused() ? PlayerStatus::PAUSED : PlayerStatus::RUNNING);
}

bool PlayerImpl::is_paused() const
{
  return clock_->is_paused();
}

rcutils_time_point_value_t PlayerImpl::get_starting_time() const
{
  return starting_time_;
}

rcutils_duration_value_t PlayerImpl::get_playback_duration() const
{
  return playback_duration_;
}

double PlayerImpl::get_rate() const
{
  return clock_->get_rate();
}

bool PlayerImpl::set_rate(double rate)
{
  bool ok = clock_->set_rate(rate);
  if (ok) {
    RCLCPP_INFO_STREAM(owner_->get_logger(), "Set rate to " << rate);
  } else {
    RCLCPP_WARN_STREAM(owner_->get_logger(), "Failed to set rate to invalid value " << rate);
  }
  progress_bar_->update(clock_->is_paused() ? PlayerStatus::PAUSED : PlayerStatus::RUNNING);
  return ok;
}

rosbag2_storage::SerializedBagMessageSharedPtr PlayerImpl::take_next_message_from_queue()
{
  // Wait until there's a message in the queue, unless there are no new messages or we have to stop
  while (!stop_playback_ && message_queue_.empty() &&
    !is_storage_completely_loaded() && rclcpp::ok())
  {
    RCLCPP_WARN_THROTTLE(
      owner_->get_logger(),
      *owner_->get_clock(),
      1000,
      "Message queue starved. Messages will be delayed. Consider "
      "increasing the --read-ahead-queue-size option.");
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }
  // Note: this only returns nullptr if no more messages
  return message_queue_.take().value_or(nullptr);
}

bool PlayerImpl::play_next()
{
  // First check if we can proceed with playing next message
  {
    rcpputils::unique_lock<std::mutex> is_in_playback_lk(is_in_playback_mutex_);
    if (!is_in_playback_) {
      RCLCPP_WARN_STREAM(owner_->get_logger(), "Called play next, but player is not playing.");
      return false;
    }
    if (!clock_->is_paused()) {
      RCLCPP_WARN_STREAM(owner_->get_logger(), "Called play next, but not in paused state.");
      progress_bar_->update(PlayerStatus::RUNNING);
      return false;
    }
  }  // Release is_in_playback_mutex_ before proceeding to avoid deadlock with
     // playback_thread_ which is waiting for this mutex to be released at the end.

  // Use RCLCPP_DEBUG_STREAM to avoid delays in the burst mode
  RCLCPP_DEBUG_STREAM(owner_->get_logger(), "Playing next message.");

  // Request to play next
  play_next_ = true;

  // Wait for play next to be done, and then return the result
  std::unique_lock<std::mutex> lk(finished_play_next_mutex_);
  // Wake up the clock in case it's in a sleep_until(time) call
  clock_->wakeup();
  finished_play_next_ = false;
  finished_play_next_cv_.wait(lk, [this] {return finished_play_next_.load();});
  play_next_ = false;
  return play_next_result_.exchange(false);
}

size_t PlayerImpl::burst(const size_t num_messages)
{
  if (!clock_->is_paused()) {
    RCLCPP_WARN_STREAM(owner_->get_logger(), "Burst can only be used when in the paused state.");
    progress_bar_->update(PlayerStatus::RUNNING);
    return 0;
  }

  progress_bar_->update(PlayerStatus::BURST);
  uint64_t messages_played = 0;

  for (auto ii = 0u; ii < num_messages || num_messages == 0; ++ii) {
    if (play_next()) {
      ++messages_played;
    } else {
      break;
    }
  }

  RCLCPP_INFO_STREAM(owner_->get_logger(), "Burst " << messages_played << " messages.");
  progress_bar_->update(clock_->is_paused() ? PlayerStatus::PAUSED : PlayerStatus::RUNNING);
  return messages_played;
}

void PlayerImpl::seek(rcutils_time_point_value_t time_point)
{
  if (ignored_when_following_clock("seek")) {
    return;
  }
  seek_playback(time_point);
}

void PlayerImpl::seek_playback(rcutils_time_point_value_t time_point)
{
  rcpputils::unique_lock<std::mutex> is_in_playback_lk(is_in_playback_mutex_);
  if (!is_in_playback_) {
    RCLCPP_WARN(owner_->get_logger(), "Called seek, but player is not playing.");
    return;
  }

  // Wait for player to be ready for playback messages from queue i.e. wait for Player:play() to
  // be called if not yet and queue to be filled with messages.
  std::unique_lock<std::mutex> lk(ready_to_play_from_queue_mutex_);
  ready_to_play_from_queue_cv_.wait(lk, [this] {return is_ready_to_play_from_queue_;});

  // Temporary stop playback in play_messages_from_queue() and block play_next()
  std::lock_guard<std::mutex> main_play_loop_lk(main_play_loop_mutex_);
  skip_message_in_main_play_loop_ = true;
  cancel_wait_for_next_message_ = true;
  // if given seek value is earlier than the beginning of the bag, then clamp
  // it to the beginning of the bag
  if (time_point < starting_time_) {
    time_point = starting_time_;
  }

  // Stop loading storage content, wait until loading thread will be finished,
  // purge message queue, seek readers to the specified time point,
  // jump clock to the specified time point and restart loading storage content.
  load_storage_content_ = false;
  if (storage_loading_future_.valid()) {storage_loading_future_.get();}

  message_queue_.purge();
  readers_->seek(time_point);
  clock_->jump(time_point);

  // Restart queuing thread
  load_storage_content_ = true;
  storage_loading_future_ =
    std::async(std::launch::async, [this]() {load_storage_content();});

  clock_->wakeup();  // Finally wake up the clock in case it's in a sleep_until(time) call
}

Player::callback_handle_t PlayerImpl::add_on_play_message_pre_callback(
  const play_msg_callback_t & callback)
{
  if (callback == nullptr) {
    return Player::invalid_callback_handle;
  }
  std::lock_guard<std::mutex> lk(on_play_msg_callbacks_mutex_);
  callback_handle_t new_handle = get_new_on_play_msg_callback_handle();
  on_play_msg_pre_callbacks_.emplace_front(play_msg_callback_data{new_handle, callback});
  return new_handle;
}

Player::callback_handle_t PlayerImpl::add_on_play_message_post_callback(
  const play_msg_callback_t & callback)
{
  if (callback == nullptr) {
    return Player::invalid_callback_handle;
  }
  std::lock_guard<std::mutex> lk(on_play_msg_callbacks_mutex_);
  callback_handle_t new_handle = get_new_on_play_msg_callback_handle();
  on_play_msg_post_callbacks_.emplace_front(play_msg_callback_data{new_handle, callback});
  return new_handle;
}

void PlayerImpl::delete_on_play_message_callback(const callback_handle_t & handle)
{
  std::lock_guard<std::mutex> lk(on_play_msg_callbacks_mutex_);
  on_play_msg_pre_callbacks_.remove_if(
    [handle](const play_msg_callback_data & data) {
      return data.handle == handle;
    });
  on_play_msg_post_callbacks_.remove_if(
    [handle](const play_msg_callback_data & data) {
      return data.handle == handle;
    });
}

bool PlayerImpl::wait_for_sent_service_requests_to_finish(
  const std::string & service_name,
  std::chrono::duration<double> timeout)
{
  bool is_requests_complete = true;
  if (!service_name.empty()) {
    auto service_event_name = rosbag2_cpp::service_name_to_service_event_topic_name(service_name);
    auto client_iter = service_clients_.find(service_event_name);
    if (client_iter != service_clients_.end()) {
      is_requests_complete = client_iter->second->wait_for_sent_requests_to_finish(timeout);
    } else {
      is_requests_complete = false;
    }
  } else {
    is_requests_complete =
      player_service_client_manager_->wait_for_sent_requests_to_finish(nullptr, timeout);
  }
  return is_requests_complete;
}

std::unordered_map<std::string,
  std::shared_ptr<rclcpp::GenericPublisher>> PlayerImpl::get_publishers()
{
  std::unordered_map<std::string, std::shared_ptr<rclcpp::GenericPublisher>> topic_to_publisher_map;
  for (const auto & [topic, pub] : publishers_) {
    topic_to_publisher_map[topic] = pub->generic_publisher();
  }
  return topic_to_publisher_map;
}

std::unordered_map<std::string,
  std::shared_ptr<rclcpp::GenericClient>> PlayerImpl::get_service_clients()
{
  std::unordered_map<std::string, std::shared_ptr<rclcpp::GenericClient>> topic_to_client_map;
  for (const auto & [service_name, client] : service_clients_) {
    topic_to_client_map[service_name] = client->generic_client();
  }
  return topic_to_client_map;
}

std::unordered_map<std::string, std::shared_ptr<rclcpp_action::GenericClient>>
PlayerImpl::get_action_clients()
{
  std::unordered_map<std::string, std::shared_ptr<rclcpp_action::GenericClient>>
  topic_to_action_client_map;
  for (const auto & [action_name, action_client] : action_clients_) {
    topic_to_action_client_map[action_name] = action_client->generic_client();
  }
  return topic_to_action_client_map;
}

bool
PlayerImpl::goal_handle_in_process(std::string action_name, const rclcpp_action::GoalUUID & goal_id)
{
  if (action_name.empty()) {
    throw(std::invalid_argument("Action name is empty."));
  }

  if (action_clients_.find(action_name) == action_clients_.end()) {
    RCLCPP_WARN(
      owner_->get_logger(),
      "Action client for action '%s' does not exist.", action_name.c_str());
    return false;
  }

  return action_clients_[action_name]->goal_handle_in_processing(goal_id);
}

rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr PlayerImpl::get_clock_publisher()
{
  return clock_publisher_;
}

bool PlayerImpl::wait_for_playback_to_start(std::chrono::duration<double> timeout)
{
  using namespace std::chrono_literals;  // NOLINT
  // Lambda for try_lock_with_timeout
  auto try_lock_with_timeout =
    [](std::mutex & mutex, std::chrono::duration<double> max_wait,
    std::chrono::milliseconds poll_interval = 10ms) -> std::unique_lock<std::mutex>
    {
      auto start = std::chrono::steady_clock::now();
      std::unique_lock<std::mutex> lock(mutex, std::defer_lock);  // Do not lock yet

      if (max_wait.count() < 0) {
      // If timeout is negative, wait indefinitely
        lock.lock();
        return lock;  // Lock acquired
      } else {
        while (std::chrono::steady_clock::now() - start < max_wait) {
          if (lock.try_lock()) {
            return lock;  // Lock acquired
          }
          std::this_thread::sleep_for(poll_interval);
        }
      }
      return {};  // Return empty (non-owning) lock
    };

  auto start = std::chrono::steady_clock::now();
  auto is_in_playback_lk = try_lock_with_timeout(is_in_playback_mutex_, timeout);
  if (!is_in_playback_lk.owns_lock()) {
    RCLCPP_DEBUG(owner_->get_logger(),
                 "Timeout occurred. The is_in_playback_mutex_ hasn't been acquired.");
    return false;
  }
  if (timeout.count() < 0) {
    is_in_playback_cv_.wait(is_in_playback_lk, [this] {return is_in_playback_.load();});
  } else {
    auto lock_duration = std::chrono::steady_clock::now() - start;
    auto residual_time =
      timeout > lock_duration ? timeout - lock_duration : std::chrono::microseconds(1);
    is_in_playback_cv_.wait_for(
      is_in_playback_lk, residual_time, [this] {return is_in_playback_.load();});
  }
  if (!is_in_playback_) {
    RCLCPP_DEBUG(owner_->get_logger(), "Timeout occurred. The play() hasn't been called.");
    return false;
  }
  auto lock_duration = std::chrono::steady_clock::now() - start;
  auto residual_time =
    timeout > lock_duration ? timeout - lock_duration : std::chrono::microseconds(1);
  auto ready_to_play_lock = try_lock_with_timeout(ready_to_play_from_queue_mutex_, residual_time);
  if (!ready_to_play_lock.owns_lock()) {
    RCLCPP_DEBUG(owner_->get_logger(),
                 "Timeout occurred. The ready_to_play_from_queue_mutex_ hasn't been acquired.");
    return false;
  }

  if (timeout.count() < 0) {
    ready_to_play_from_queue_cv_.wait(
      ready_to_play_lock, [this] {return is_ready_to_play_from_queue_;});
    return true;
  } else {
    lock_duration = std::chrono::steady_clock::now() - start;
    residual_time = timeout > lock_duration ?
      timeout - lock_duration : std::chrono::microseconds(1);

    ready_to_play_from_queue_cv_.wait_for(
      ready_to_play_lock, residual_time, [this] {return is_ready_to_play_from_queue_;}
    );
    RCLCPP_DEBUG(owner_->get_logger(), "is_ready_to_play_from_queue_: %s",
                 is_ready_to_play_from_queue_ ? "true" : "false");
    return is_ready_to_play_from_queue_;
  }
}

size_t PlayerImpl::get_number_of_registered_on_play_msg_pre_callbacks()
{
  size_t callback_counter = 0;
  std::lock_guard<std::mutex> lk(on_play_msg_callbacks_mutex_);
  for (auto & pre_callback_data : on_play_msg_pre_callbacks_) {
    (void)pre_callback_data;
    callback_counter++;
  }
  return callback_counter;
}

size_t PlayerImpl::get_number_of_registered_on_play_msg_post_callbacks()
{
  size_t callback_counter = 0;
  std::lock_guard<std::mutex> lk(on_play_msg_callbacks_mutex_);
  for (auto & post_callback_data : on_play_msg_post_callbacks_) {
    (void)post_callback_data;
    callback_counter++;
  }
  return callback_counter;
}

Player::callback_handle_t PlayerImpl::get_new_on_play_msg_callback_handle()
{
  static std::atomic<callback_handle_t> handle_count{0};
  return handle_count.fetch_add(1, std::memory_order_relaxed) + 1;
}

void PlayerImpl::wait_for_filled_queue() const
{
  while (
    message_queue_.size() < play_options_.read_ahead_queue_size &&
    !is_storage_completely_loaded() && rclcpp::ok() && !stop_playback_)
  {
    std::this_thread::sleep_for(queue_read_wait_period_);
  }
}

void PlayerImpl::load_storage_content()
{
  auto queue_lower_boundary =
    static_cast<size_t>(play_options_.read_ahead_queue_size * read_ahead_lower_bound_percentage_);
  auto queue_upper_boundary = play_options_.read_ahead_queue_size;

  while (load_storage_content_ && !stop_playback_ && readers_->has_next()) {
    // The message queue size may get smaller after this, but that's OK
    const size_t message_queue_size = message_queue_.size();
    if (message_queue_size <= queue_lower_boundary) {
      enqueue_up_to_boundary(queue_upper_boundary, message_queue_size);
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
}

void PlayerImpl::enqueue_up_to_boundary(size_t boundary, size_t message_queue_size)
{
  while (load_storage_content_ && message_queue_size < boundary) {
    auto next_message = readers_->get_next_message_in_chronological_order();
    if (next_message != nullptr) {
      message_queue_.push(next_message);
      message_queue_size++;
    } else {
      // If we have no more messages, we shall stop reading and exit the loop to avoid endless
      // cycle.
      break;
    }
  }
}

void PlayerImpl::play_messages_from_queue()
{
  rosbag2_storage::SerializedBagMessageSharedPtr message_ptr = nullptr;
  { // Notify play_next()/seek() that we are ready for playback
    std::lock_guard<std::mutex> lk(ready_to_play_from_queue_mutex_);
    is_ready_to_play_from_queue_ = true;
    //  Take the first message from the queue under the lock to avoid race with seek(time_point)
    message_ptr = take_next_message_from_queue();
  }
  ready_to_play_from_queue_cv_.notify_all();

  // Timestamp of the last message published, used to tell whether a backward jump of /clock
  // reaches back to messages that were already played.
  rcutils_time_point_value_t last_published_timestamp =
    std::numeric_limits<rcutils_time_point_value_t>::min();
  if (play_options_.use_sim_time) {
    clock_jumped_back_ = false;
    const auto clock_time = clock_->now();
    if (clock_time > starting_time_) {
      // Joining a simulation that is already running. Continue from where it is instead of
      // publishing everything that is already due in one burst.
      if (clock_time > readers_->get_latest_timestamp()) {
        RCLCPP_WARN_STREAM(
          owner_->get_logger(),
          "ROS time on /clock (" << clock_time << " ns) is already past the end of the bag.");
      }
      seek_playback(clock_time);
      last_published_timestamp = clock_time - 1;
    }
  }

  // While we haven't stopped playing, try to play messages and wait for a potential request to play
  // the next message.
  std::unique_lock<std::mutex> main_play_loop_lk(main_play_loop_mutex_);
  while (rclcpp::ok() && !stop_playback_) {
    main_play_loop_lk.unlock();  // Unlock while we are waiting/sleeping
    if (is_paused()) {
      // If we're paused, we need to wait until the stop of playback or until we get a play next.
      // Also while we're in a pause state, make sure we don't return if we happen to be at the end
      // of the queue. We need to be able to make seek back in time from the end of the queue
      // while in pause.
      while (rclcpp::ok() && is_paused() && !stop_playback_ && !play_next_.load()) {
        // When clock is in pause mode, sleep_until() will be blocked until we wake it up or
        // change the clock state from pause to resume, so this is not a tight busy loop on pause.
        (void)clock_->sleep_until(clock_->now());
        // Stop sleeping if cancelled
        if (std::atomic_exchange(&cancel_wait_for_next_message_, false)) {
          break;
        }
      }
      if (!is_paused()) {
        main_play_loop_lk.lock();
        continue;  // If we just exited from the pause mode, go back to the top of the loop to
        // handle the non-paused case
      }
    } else {
      // While there's a message to play, and we haven't reached the end yet.
      if (message_ptr == nullptr ||
        shall_stop_at_timestamp(get_message_order_timestamp(message_ptr)))
      {
        break;
      }
      // Sleep until the message's replay time, do not move on until sleep_until returns true
      // However, skip sleeping if we're trying to play the next message
      rcutils_time_point_value_t previous_clock_time = clock_->now();
      auto clock_changed_at = steady_clock_.now();
      while (rclcpp::ok() && !stop_playback_ && !play_next_.load() &&
        !clock_->sleep_until(get_message_order_timestamp(message_ptr)))
      {
        // Stop sleeping if cancelled
        if (std::atomic_exchange(&cancel_wait_for_next_message_, false)) {
          break;
        }
        if (play_options_.use_sim_time) {
          if (clock_jumped_back_.exchange(false) && !stop_playback_) {
            const auto resume_from = std::max(clock_->now(), starting_time_);
            if (resume_from <= last_published_timestamp) {
              // Messages at or after the new time were already published, play them again.
              RCLCPP_WARN_STREAM(
                owner_->get_logger(),
                "ROS time on /clock jumped backwards, playing again from " << resume_from <<
                  " ns.");
              seek_playback(resume_from);
              last_published_timestamp = resume_from - 1;
              break;
            }
          }
          // Tell the user why nothing is happening if /clock is missing or has stopped.
          const auto clock_time = clock_->now();
          if (clock_time != previous_clock_time) {
            previous_clock_time = clock_time;
            clock_changed_at = steady_clock_.now();
          } else if (steady_clock_.now() - clock_changed_at > rclcpp::Duration(2, 0)) {
            RCLCPP_WARN_STREAM_THROTTLE(
              owner_->get_logger(), steady_clock_, 5000,
              "Waiting for /clock to reach " << get_message_order_timestamp(message_ptr) <<
                " ns, it has been at " << clock_time << " ns for over 2 seconds.");
          }
        }
      }
    }

    main_play_loop_lk.lock();
    if (!stop_playback_) {
      // This means that the message we took from the queue's top was invalidated after a seek(),
      // so we need to take a fresh element from the top of the queue, unless we have to stop
      if (skip_message_in_main_play_loop_) {
        skip_message_in_main_play_loop_ = false;
        cancel_wait_for_next_message_ = false;
        message_ptr = take_next_message_from_queue();
        continue;
      }

      if (message_ptr == nullptr) {
        // We can get here with a null message_ptr if we are processing play_next() but there are
        // actually no more messages to play. In that case, we just notify play_next(). Or if we
        // have reached the end of playback and resumed playback from pause mode. In this case,
        // we need to continue loop to gracefully exit from play_messages_from_queue()
        if (play_next_.load()) {
          play_next_ = false;
          std::lock_guard<std::mutex> lk(finished_play_next_mutex_);
          finished_play_next_ = true;
          play_next_result_ = false;
          finished_play_next_cv_.notify_all();
        }
        continue;
      }

      bool message_published = false;
      // We shall respect shall_stop_at_timestamp() even do play_next in pause mode
      if (!shall_stop_at_timestamp(get_message_order_timestamp(message_ptr))) {
        message_published = publish_message(message_ptr);
        last_published_timestamp = get_message_order_timestamp(message_ptr);
      }

      // If we tried to publish because of play_next(), jump the clock
      if (play_next_.load()) {
        clock_->jump(get_message_order_timestamp(message_ptr));
        play_next_ = false;
        std::lock_guard<std::mutex> lk(finished_play_next_mutex_);
        finished_play_next_ = true;
        play_next_result_ = message_published;
        finished_play_next_cv_.notify_all();
      }
      // Updating progress bar in this code section protected
      // by the mutex main_play_loop_mutex_.
      const auto current_player_status = progress_bar_->get_player_status();
      switch (current_player_status) {
        case PlayerStatus::PAUSED:
          // Update progress bar without delays for each explicit play_next() call
          progress_bar_->update(PlayerStatus::PAUSED, get_message_order_timestamp(message_ptr));
          break;
        case PlayerStatus::BURST:
          // Limit progress bar update in burst mode
          progress_bar_->update_with_limited_rate(
            PlayerStatus::BURST, get_message_order_timestamp(message_ptr));
          break;
        default:
          progress_bar_->update_with_limited_rate(
            PlayerStatus::RUNNING, get_message_order_timestamp(message_ptr));
          break;
      }
    }
    message_ptr = take_next_message_from_queue();
  }
  // Note: We are still under the lock of main_play_loop_mutex_ here
  {
    // Unlock main_play_loop_lk to avoid potential deadlocks with stop() and seek() which also try
    // to lock is_in_playback_mutex_ first and then main_play_loop_mutex_.
    if (main_play_loop_lk.owns_lock()) {main_play_loop_lk.unlock();}

    // Lock is_in_playback_mutex_ here to make sure that we won't have a race condition between
    // wait_for_playback_to_start() and when we started and finished playback before checking for
    // the is_ready_to_play_from_queue_ in the wait_for_playback_to_start() function.
    // i.e., to make sure that when wait_for_playback_to_start() is about to check for the
    // is_ready_to_play_from_queue_ after being notified that playback is started, the playback
    // thread won't just finish and reset the state of the is_ready_to_play_from_queue_ to false
    // before wait_for_playback_to_start() will check it.
    rcpputils::unique_lock<std::mutex> is_in_playback_lk(is_in_playback_mutex_);

    // Set is_ready_to_play_from_queue_ to false at the end of play_messages_from_queue() to
    // make sure that we won't have a race condition between seek() and play_messages_from_queue()
    // when play_options_.loop = true. i.e., To avoid overriding the seek operation when play loops
    // back to the beginning, the main_play_loop_mutex_ unlocked, and the seek(timestamp) is called.
    // In this case, the readers and queues would be reset to the beginning of the bag in the
    // following initialization of play loop before play_messages_from_queue() is called again,
    // effectively dismissing the seek operation.
    std::lock_guard<std::mutex> lk(ready_to_play_from_queue_mutex_);
    is_ready_to_play_from_queue_ = false;
  }
  ready_to_play_from_queue_cv_.notify_all();
}

rcutils_time_point_value_t PlayerImpl::get_message_order_timestamp(
  const rosbag2_storage::SerializedBagMessageSharedPtr & message) const
{
  switch (play_options_.message_order) {
    case MessageOrder::RECEIVED_TIMESTAMP:
      return message->recv_timestamp;
    case MessageOrder::SENT_TIMESTAMP:
      return message->send_timestamp;
    default:
      throw std::runtime_error(
        "unknown MessageOrder: " +
        std::to_string(
          static_cast<std::underlying_type_t<MessageOrder>>(play_options_.message_order)));
  }
}

namespace
{
enum class TopicKind
{
  GENERIC_TOPIC,
  SERVICE_EVENT_TOPIC,
  ACTION_INTERFACE_TOPIC
};

bool allow_topic(
  TopicKind topic_type,
  const std::string & topic_name,
  const rosbag2_storage::StorageFilter & storage_filter)
{
  auto & include_topics = storage_filter.topics;
  auto & exclude_topics = storage_filter.exclude_topics;
  auto & include_services = storage_filter.services_events;
  auto & exclude_services = storage_filter.exclude_service_events;
  auto & include_actions = storage_filter.actions_interfaces;
  auto & exclude_actions = storage_filter.exclude_actions_interfaces;
  auto & regex = storage_filter.regex;
  auto & regex_to_exclude = storage_filter.regex_to_exclude;

  // Check if topic is in the exclude list
  switch (topic_type) {
    case TopicKind::GENERIC_TOPIC:
      {
        if (!exclude_topics.empty()) {
          auto it = std::find(exclude_topics.begin(), exclude_topics.end(), topic_name);
          if (it != exclude_topics.end()) {
            return false;
          }
        }
        break;
      }
    case TopicKind::SERVICE_EVENT_TOPIC:
      {
        if (!exclude_services.empty()) {
          auto it = std::find(exclude_services.begin(), exclude_services.end(), topic_name);
          if (it != exclude_services.end()) {
            return false;
          }
        }
        break;
      }
    case TopicKind::ACTION_INTERFACE_TOPIC:
      {
        if (!exclude_topics.empty()) {
          auto it = std::find(exclude_actions.begin(), exclude_actions.end(), topic_name);
          if (it != exclude_actions.end()) {
            return false;
          }
        }
        break;
      }
    default:
      {
        throw std::out_of_range("Unknown topic type. It should be one of GENERIC_TOPIC, "
          "SERVICE_EVENT_TOPIC or ACTION_INTERFACE_TOPIC.");
      }
  }

  // Check if topic match the regex to exclude
  if (!regex_to_exclude.empty()) {
    std::smatch m;
    std::regex re(regex_to_exclude);

    if (std::regex_match(topic_name, m, re)) {
      return false;
    }
  }

  bool set_include = false;
  switch (topic_type) {
    case TopicKind::GENERIC_TOPIC:
      {
        set_include = !include_topics.empty();
        break;
      }
    case TopicKind::SERVICE_EVENT_TOPIC:
      {
        set_include = !include_services.empty();
        break;
      }
    case TopicKind::ACTION_INTERFACE_TOPIC:
      {
        set_include = !include_actions.empty();
        break;
      }
  }
  bool set_regex = !regex.empty();

  if (set_include || set_regex) {
    switch (topic_type) {
      case TopicKind::GENERIC_TOPIC:
        {
          auto iter = std::find(include_topics.begin(), include_topics.end(), topic_name);
          if (iter == include_topics.end()) {
            // If include_topics is set and regex isn't set, topic must be in include_topics.
            if (!set_regex) {
              return false;
            }
          } else {
            return true;
          }
          break;
        }
      case TopicKind::SERVICE_EVENT_TOPIC:
        {
          auto iter = std::find(include_services.begin(), include_services.end(), topic_name);
          if (iter == include_services.end()) {
            // If include_service is set and regex isn't set, topic must be in include_service.
            if (!set_regex) {
              return false;
            }
          } else {
            return true;
          }
          break;
        }
      case TopicKind::ACTION_INTERFACE_TOPIC:
        {
          auto iter = std::find(include_actions.begin(), include_actions.end(), topic_name);
          if (iter == include_actions.end()) {
            // If include_actions is set and regex isn't set, topic must be in include_actions.
            if (!set_regex) {
              return false;
            }
          } else {
            return true;
          }
          break;
        }
    }

    if (set_regex) {
      std::smatch m;
      std::regex re(regex);

      if (!std::regex_match(topic_name, m, re)) {
        return false;
      }
    }
  }

  return true;
}

TopicKind get_topic_kind(const rosbag2_storage::TopicMetadata & topic)
{
  if (rosbag2_cpp::is_topic_belong_to_action(topic.name, topic.type)) {
    return TopicKind::ACTION_INTERFACE_TOPIC;
  } else if (rosbag2_cpp::is_service_event_topic(topic.name, topic.type)) {
    return TopicKind::SERVICE_EVENT_TOPIC;
  }
  return TopicKind::GENERIC_TOPIC;
}

std::string format_topic_list(const std::vector<std::string> & topics)
{
  std::string list;
  for (const auto & topic : topics) {
    list += "\n  " + topic;
  }
  return list;
}
}  // namespace

rosbag2_storage::StorageFilter PlayerImpl::build_storage_filter() const
{
  rosbag2_storage::StorageFilter storage_filter;
  storage_filter.topics = play_options_.topics_to_filter;
  storage_filter.services_events = play_options_.services_to_filter;
  for (const auto & action : play_options_.actions_to_filter) {
    auto action_interfaces = rosbag2_cpp::action_name_to_action_interface_names(action);
    storage_filter.actions_interfaces.insert(
      storage_filter.actions_interfaces.end(),
      std::make_move_iterator(action_interfaces.begin()),
      std::make_move_iterator(action_interfaces.end()));
  }
  storage_filter.regex = play_options_.regex_to_filter;
  storage_filter.regex_to_exclude = play_options_.exclude_regex_to_filter;
  storage_filter.exclude_topics = play_options_.exclude_topics_to_filter;
  storage_filter.exclude_service_events = play_options_.exclude_services_to_filter;
  for (const auto & action : play_options_.exclude_actions_to_filter) {
    auto action_interfaces = rosbag2_cpp::action_name_to_action_interface_names(action);
    storage_filter.exclude_actions_interfaces.insert(
      storage_filter.exclude_actions_interfaces.end(),
      std::make_move_iterator(action_interfaces.begin()),
      std::make_move_iterator(action_interfaces.end()));
  }
  // Exclude the topics found to be undecodable by resolve_playable_topics() as well.
  storage_filter.exclude_topics.insert(
    storage_filter.exclude_topics.end(),
    undecodable_topics_to_exclude_.begin(), undecodable_topics_to_exclude_.end());
  storage_filter.exclude_service_events.insert(
    storage_filter.exclude_service_events.end(),
    undecodable_service_events_to_exclude_.begin(), undecodable_service_events_to_exclude_.end());
  storage_filter.exclude_actions_interfaces.insert(
    storage_filter.exclude_actions_interfaces.end(),
    undecodable_action_interfaces_to_exclude_.begin(),
    undecodable_action_interfaces_to_exclude_.end());
  return storage_filter;
}

void PlayerImpl::resolve_playable_topics()
{
  // The readers refuse to deliver messages whose serialization format differs from the local
  // rmw serialization format and cannot be converted, which happens for bags with mixed
  // serialization formats. When such a topic was requested by name in the play options, refuse
  // to play; when it is only selected implicitly, by the play-everything default or by a
  // matching regex, exclude it from playback with a warning, matching how topics whose type
  // has no typesupport locally are skipped in prepare_publishers().
  std::unordered_set<std::string> undeliverable_topic_names;
  for (const auto & topic : readers_->get_undeliverable_topics()) {
    undeliverable_topic_names.insert(topic.name);
  }
  if (undeliverable_topic_names.empty()) {
    return;
  }

  // The undecodable_*_to_exclude_ lists are still empty at this point, so this filter reflects
  // the play options alone.
  const rosbag2_storage::StorageFilter storage_filter = build_storage_filter();
  const std::string rmw_serialization_format = rmw_get_serialization_format();
  std::vector<std::string> requested_undecodable_topics;
  std::vector<std::string> excluded_topics;
  bool playable_topic_selected = false;
  for (const auto & topic : readers_->get_all_topics_and_types()) {
    const TopicKind topic_kind = get_topic_kind(topic);
    if (!allow_topic(topic_kind, topic.name, storage_filter)) {
      continue;
    }
    if (undeliverable_topic_names.count(topic.name) == 0) {
      playable_topic_selected = true;
      continue;
    }
    const std::vector<std::string> * requested_names = nullptr;
    std::vector<std::string> * names_to_exclude = nullptr;
    switch (topic_kind) {
      case TopicKind::GENERIC_TOPIC:
        requested_names = &storage_filter.topics;
        names_to_exclude = &undecodable_topics_to_exclude_;
        break;
      case TopicKind::SERVICE_EVENT_TOPIC:
        requested_names = &storage_filter.services_events;
        names_to_exclude = &undecodable_service_events_to_exclude_;
        break;
      case TopicKind::ACTION_INTERFACE_TOPIC:
        requested_names = &storage_filter.actions_interfaces;
        names_to_exclude = &undecodable_action_interfaces_to_exclude_;
        break;
    }
    if (std::find(requested_names->begin(), requested_names->end(), topic.name) !=
      requested_names->end())
    {
      requested_undecodable_topics.push_back(
        "'" + topic.name + "' (" + topic.serialization_format + ")");
    } else {
      if (std::find(names_to_exclude->begin(), names_to_exclude->end(), topic.name) ==
        names_to_exclude->end())
      {
        // A topic recorded in several bags shall be excluded and reported only once.
        names_to_exclude->push_back(topic.name);
        excluded_topics.push_back("'" + topic.name + "' (" + topic.serialization_format + ")");
      }
    }
  }

  if (!requested_undecodable_topics.empty()) {
    throw std::runtime_error(
            "Cannot play because the following requested topics have a serialization format "
            "which differs from the local rmw serialization format '" +
            rmw_serialization_format + "' and cannot be converted:" +
            format_topic_list(requested_undecodable_topics) +
            "\nRemove these topics from the ros2 bag play options --topics, --services or "
            "--actions to play the rest of the bag.");
  }
  if (excluded_topics.empty()) {
    return;  // Everything selected for playback can be played.
  }
  if (!playable_topic_selected) {
    // Refuse to play a bag none of whose topics can be played; otherwise playback would
    // "succeed" without publishing a single message.
    throw std::runtime_error(
            "Cannot play because no topics would be left to play after excluding the "
            "following topics, whose serialization format differs from the local rmw "
            "serialization format '" + rmw_serialization_format + "' and cannot be converted:" +
            format_topic_list(excluded_topics));
  }
  RCLCPP_WARN(
    owner_->get_logger(),
    "Excluding the following topics from playback: their serialization format differs from "
    "the local rmw serialization format '%s' and cannot be converted:%s"
    "\nSelect or exclude topics explicitly, e.g. with the ros2 bag play options --topics, "
    "--exclude-topics or --exclude-regex, to silence this warning.",
    rmw_serialization_format.c_str(), format_topic_list(excluded_topics).c_str());
}

void PlayerImpl::prepare_publishers()
{
  const rosbag2_storage::StorageFilter storage_filter = build_storage_filter();

  readers_->set_filter(storage_filter);

  // Create /clock publisher
  if (play_options_.clock_publish_frequency > 0.f || play_options_.clock_publish_on_topic_publish) {
    // NOTE: PlayerClock does not own this publisher because rosbag2_cpp
    // should not own transport-based functionality
    clock_publisher_ = owner_->create_publisher<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS());
  }

  if (play_options_.clock_publish_frequency > 0.f) {
    const auto publish_period = std::chrono::nanoseconds(
      static_cast<uint64_t>(RCUTILS_S_TO_NS(1) / play_options_.clock_publish_frequency));

    clock_publish_timer_ = owner_->create_wall_timer(
      publish_period, [this]() {
        publish_clock_update();
      }, nullptr, false);
  }

  if (play_options_.clock_publish_on_topic_publish) {
    add_on_play_message_pre_callback(
      [this](const std::shared_ptr<rosbag2_storage::SerializedBagMessage> msg) {
        if (play_options_.clock_trigger_topics.empty()) {
          publish_clock_update();
        } else {
          for (const auto & topic : play_options_.clock_trigger_topics) {
            if (topic == msg->topic_name) {
              publish_clock_update();
              break;
            }
          }
        }
      });
  }

  // Create topic publishers
  // We could have duplicate topic names here, but we correctly handle it when creating publishers
  std::vector<rosbag2_storage::TopicMetadata> topics = readers_->get_all_topics_and_types();
  std::string topic_without_support_acked;
  for (const auto & topic : topics) {
    TopicKind topic_kind = get_topic_kind(topic);

    if (topic_kind == TopicKind::ACTION_INTERFACE_TOPIC && play_options_.send_actions_as_client) {
      // Check if action client was created
      auto action_name = rosbag2_cpp::action_interface_name_to_action_name(topic.name);
      if (action_clients_.find(action_name) != action_clients_.end()) {
        continue;
      }

      // filter action topics to add clients if necessary
      if (!allow_topic(topic_kind, topic.name, storage_filter)) {
        continue;
      }

      auto action_type = rosbag2_cpp::get_action_type_for_info(topic.type);
      if (action_type.empty()) {
        // Skip cancel_goal event topics and status topics since these topic types cannot be
        // converted to action type.
        continue;
      }

      try {
        auto generic_client = rclcpp_action::create_generic_client(
          owner_, action_name, action_type);
        auto player_client = std::make_shared<PlayerActionClient>(
          std::move(generic_client), action_name, action_type, owner_->get_logger());
        action_clients_.insert(std::make_pair(action_name, player_client));
      } catch (const std::runtime_error & e) {
        RCLCPP_WARN(
          owner_->get_logger(),
          "Ignoring a action '%s', reason: %s.", action_name.c_str(), e.what());
      }
    } else if (topic_kind == TopicKind::SERVICE_EVENT_TOPIC && // NOLINT: conflict with uncrustify
      play_options_.publish_service_requests)
    {
      // Check if sender was created
      if (service_clients_.find(topic.name) != service_clients_.end()) {
        continue;
      }

      // filter service event topic to add client if necessary
      if (!allow_topic(topic_kind, topic.name, storage_filter)) {
        continue;
      }

      auto service_name = rosbag2_cpp::service_event_topic_name_to_service_name(topic.name);
      auto service_type = rosbag2_cpp::service_event_topic_type_to_service_type(topic.type);
      try {
        auto generic_client = owner_->create_generic_client(service_name, service_type);
        auto player_client = std::make_shared<PlayerServiceClient>(
          std::move(generic_client), service_name, topic.type, owner_->get_logger(),
          player_service_client_manager_);
        service_clients_.insert(std::make_pair(topic.name, player_client));
      } catch (const std::runtime_error & e) {
        RCLCPP_WARN(
          owner_->get_logger(),
          "Ignoring a service '%s', reason: %s.", service_name.c_str(), e.what());
      }
    } else {
      // Check if sender was created
      if (publishers_.find(topic.name) != publishers_.end()) {
        continue;
      }

      // filter topics to add publishers if necessary
      if (!allow_topic(topic_kind, topic.name, storage_filter)) {
        continue;
      }

      auto topic_qos = publisher_qos_for_topic(
        topic, topic_qos_profile_overrides_,
        owner_->get_logger());
      try {
        std::shared_ptr<rclcpp::GenericPublisher> pub =
          owner_->create_generic_publisher(topic.name, topic.type, topic_qos);
        std::shared_ptr<PlayerPublisher> player_pub =
          std::make_shared<PlayerPublisher>(std::move(pub), play_options_.disable_loan_message);
        publishers_.insert(std::make_pair(topic.name, player_pub));
        if (play_options_.wait_acked_timeout >= 0 &&
          topic_qos.reliability() == rclcpp::ReliabilityPolicy::BestEffort)
        {
          topic_without_support_acked += topic.name + ", ";
        }
      } catch (const std::runtime_error & e) {
        // using a warning log seems better than adding a new option
        // to ignore some unknown message type library
        RCLCPP_WARN(
          owner_->get_logger(),
          "Ignoring a topic '%s', reason: %s.", topic.name.c_str(), e.what());
      }
    }
  }

  if (!topic_without_support_acked.empty()) {
    // remove the last ", "
    topic_without_support_acked.erase(
      topic_without_support_acked.end() - 2,
      topic_without_support_acked.end());

    RCLCPP_WARN(
      owner_->get_logger(),
      "--wait-for-all-acked is invalid for the below topics since reliability of QOS is "
      "BestEffort.\n%s", topic_without_support_acked.c_str());
  }

  // Create a publisher and callback for when encountering a split in the input
  rosbag2_storage::Rosbag2QoS split_event_qos = rosbag2_storage::Rosbag2QoS::EventQoS();
  auto read_split_topic_name = rclcpp::expand_topic_or_service_name(
    kDefaultReadSplitTopicName, owner_->get_name(), owner_->get_namespace(), false);
  if (play_options_.topic_qos_profile_overrides.find(read_split_topic_name) !=
    play_options_.topic_qos_profile_overrides.end())
  {
    const auto & override_qos = play_options_.topic_qos_profile_overrides.at(read_split_topic_name);
    split_event_qos = rosbag2_storage::Rosbag2QoS(override_qos);
    RCLCPP_DEBUG(owner_->get_logger(),
      "Using overridden QoS profile: \n%s\nfor '%s' topic.",
      split_event_qos.to_string().c_str(), read_split_topic_name.c_str());
  }

  split_event_pub_ = owner_->create_publisher<rosbag2_interfaces::msg::ReadSplitEvent>(
    kDefaultReadSplitTopicName, split_event_qos);
  rosbag2_cpp::bag_events::ReaderEventCallbacks callbacks;
  callbacks.read_split_callback =
    [this](rosbag2_cpp::bag_events::BagSplitInfo & info) {
      auto message = rosbag2_interfaces::msg::ReadSplitEvent();
      message.closed_file = info.closed_file;
      message.opened_file = info.opened_file;
      message.node_name = owner_->get_fully_qualified_name();
      split_event_pub_->publish(message);
    };
  readers_->add_event_callbacks(callbacks);
}

void PlayerImpl::run_play_msg_pre_callbacks(
  rosbag2_storage::SerializedBagMessageSharedPtr message)
{
  std::lock_guard<std::mutex> lk(on_play_msg_callbacks_mutex_);
  for (auto & pre_callback_data : on_play_msg_pre_callbacks_) {
    if (pre_callback_data.callback != nullptr) {  // Sanity check
      pre_callback_data.callback(message);
    }
  }
}

void PlayerImpl::run_play_msg_post_callbacks(
  rosbag2_storage::SerializedBagMessageSharedPtr message)
{
  std::lock_guard<std::mutex> lk(on_play_msg_callbacks_mutex_);
  for (auto & post_callback_data : on_play_msg_post_callbacks_) {
    if (post_callback_data.callback != nullptr) {  // Sanity check
      post_callback_data.callback(message);
    }
  }
}

bool PlayerImpl::publish_message_by_player_publisher(
  PlayerPublisherSharedPtr & player_publisher,
  rosbag2_storage::SerializedBagMessageSharedPtr & message)
{
  bool message_published = false;
  bool pre_callbacks_failed = true;
  try {
    // Calling on play message pre-callbacks
    run_play_msg_pre_callbacks(message);
    pre_callbacks_failed = false;
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(owner_->get_logger(),
      "Failed to call on play message pre-callback on '" << message->topic_name <<
      "' topic. \nError: " << e.what());
  }

  if (!pre_callbacks_failed) {
    try {
      player_publisher->publish(rclcpp::SerializedMessage(*message->serialized_data));
      message_published = true;
    } catch (const std::exception & e) {
      RCLCPP_ERROR_STREAM(owner_->get_logger(),
        "Failed to publish message on '" << message->topic_name <<
        "' topic. \nError: " << e.what());
    }
  }

  try {
    // Calling on play message post-callbacks
    run_play_msg_post_callbacks(message);
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(owner_->get_logger(),
      "Failed to call on play message post-callback on '" << message->topic_name <<
      "' topic. \nError: " << e.what());
  }
  return message_published;
}

bool PlayerImpl::publish_message_by_player_service_client(
  PlayerServiceClientSharedPtr & service_client,
  rosbag2_storage::SerializedBagMessageSharedPtr & message)
{
  auto service_event = service_client->deserialize_service_event(*message->serialized_data);
  if (!service_event) {
    RCLCPP_ERROR_STREAM(
      owner_->get_logger(), "Failed to deserialize service event message for '" <<
        service_client->get_service_name() << "' service!\n");
    return false;
  }

  try {
    auto [service_event_type, client_gid] =
      service_client->get_service_event_type_and_client_gid(service_event);
    // Ignore response message
    if (service_event_type == service_msgs::msg::ServiceEventInfo::RESPONSE_SENT ||
      service_event_type == service_msgs::msg::ServiceEventInfo::RESPONSE_RECEIVED)
    {
      return false;
    }

    if (play_options_.service_requests_source == ServiceRequestsSource::SERVER_INTROSPECTION &&
      service_event_type != service_msgs::msg::ServiceEventInfo::REQUEST_RECEIVED)
    {
      return false;
    }

    if (play_options_.service_requests_source == ServiceRequestsSource::CLIENT_INTROSPECTION &&
      service_event_type != service_msgs::msg::ServiceEventInfo::REQUEST_SENT)
    {
      return false;
    }

    if (!service_client->generic_client()->service_is_ready()) {
      RCLCPP_ERROR(
        owner_->get_logger(), "Service request hasn't been sent. The '%s' service isn't ready !",
        service_client->get_service_name().c_str());
      return false;
    }

    if (!service_client->is_service_event_include_request_message(service_event)) {
      if (service_event_type == service_msgs::msg::ServiceEventInfo::REQUEST_RECEIVED) {
        RCUTILS_LOG_WARN_ONCE_NAMED(
          ROSBAG2_TRANSPORT_PACKAGE_NAME,
          "Can't send service request. "
          "The configuration of introspection for '%s' was metadata only on service side!",
          service_client->get_service_name().c_str());
      } else if (service_event_type == service_msgs::msg::ServiceEventInfo::REQUEST_SENT) {
        RCUTILS_LOG_WARN_ONCE_NAMED(
          ROSBAG2_TRANSPORT_PACKAGE_NAME,
          "Can't send service request. "
          "The configuration of introspection for '%s' client [ID: %s]` was metadata only!",
          service_client->get_service_name().c_str(),
          rosbag2_cpp::client_id_to_string(client_gid).c_str());
      }
      return false;
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(
      owner_->get_logger(), "Failed to send request on '" <<
        rosbag2_cpp::service_event_topic_name_to_service_name(message->topic_name) <<
        "' service. \nError: " << e.what());
    return false;
  }

  bool pre_callbacks_failed = true;
  try {
    // Calling on play service pre-callbacks
    run_play_msg_pre_callbacks(message);
    pre_callbacks_failed = false;
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(owner_->get_logger(),
      "Failed to call on play service pre-callback on '" <<
      rosbag2_cpp::service_event_topic_name_to_service_name(message->topic_name) <<
      "' service. \nError: " << e.what());
  }

  bool message_published = false;
  if (!pre_callbacks_failed) {
    try {
      service_client->async_send_request(service_event);
      message_published = true;
    } catch (const std::exception & e) {
      RCLCPP_ERROR_STREAM(
        owner_->get_logger(), "Failed to send request on '" <<
          rosbag2_cpp::service_event_topic_name_to_service_name(message->topic_name) <<
          "' service. \nError: " << e.what());
    }
  }

  try {
    // Calling on play service post-callbacks
    run_play_msg_post_callbacks(message);
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(owner_->get_logger(),
      "Failed to call on play service post-callback on '" <<
      rosbag2_cpp::service_event_topic_name_to_service_name(message->topic_name) <<
      "' service. \nError: " << e.what());
  }

  return message_published;
}

bool PlayerImpl::publish_message_by_play_action_client(
  PlayerActionClientSharedPtr & action_client,
  rosbag2_cpp::ActionInterfaceType action_interface_type,
  rosbag2_storage::SerializedBagMessageSharedPtr & message)
{
  std::shared_ptr<uint8_t[]> type_erased_service_event;
  PlayerActionClient::ServiceEventType service_event_type;
  switch (action_interface_type) {
    case rosbag2_cpp::ActionInterfaceType::SendGoalEvent:
      type_erased_service_event =
        action_client->deserialize_send_goal_service_event(*message->serialized_data);
      service_event_type = action_client->get_service_event_type(
        type_erased_service_event,
        PlayerActionClient::ServiceInterfaceInAction::SEND_GOAL_SERVICE);
      break;
    case rosbag2_cpp::ActionInterfaceType::CancelGoalEvent:
      type_erased_service_event =
        action_client->deserialize_cancel_goal_service_event(*message->serialized_data);
      service_event_type = action_client->get_service_event_type(
        type_erased_service_event,
        PlayerActionClient::ServiceInterfaceInAction::CANCEL_GOAL_SERVICE);
      break;
    case rosbag2_cpp::ActionInterfaceType::GetResultEvent:
      type_erased_service_event =
        action_client->deserialize_get_result_service_event(*message->serialized_data);
      service_event_type = action_client->get_service_event_type(
        type_erased_service_event,
        PlayerActionClient::ServiceInterfaceInAction::GET_RESULT_SERVICE);
      break;
    default:
      // Never go here
      throw std::logic_error("Wrong action interface type.");
  }

  if (!type_erased_service_event) {
    return false;
  }

  // Ignore all response messages
  if (service_event_type == PlayerActionClient::ServiceEventType::RESPONSE_SENT ||
    service_event_type == PlayerActionClient::ServiceEventType::RESPONSE_RECEIVED)
  {
    return true;
  }

  // The request sent comes from the server or client side matches the user setting.
  if (play_options_.service_requests_source == ServiceRequestsSource::SERVER_INTROSPECTION) {
    if (service_event_type == PlayerActionClient::ServiceEventType::REQUEST_SENT) {
      // Ignore request message from service client
      return true;
    }
  } else {
    // ServiceRequestsSource::CLIENT_INTROSPECTION
    if (service_event_type == PlayerActionClient::ServiceEventType::REQUEST_RECEIVED) {
      // Ignore request message from service server
      return true;
    }
  }

  if (!action_client->generic_client()->action_server_is_ready()) {
    RCLCPP_ERROR(
      owner_->get_logger(), "The action server '%s' isn't ready !",
      action_client->get_action_name().c_str());
    return false;
  }

  bool pre_callbacks_failed = true;
  try {
    // Calling on play action pre-callbacks
    run_play_msg_pre_callbacks(message);
    pre_callbacks_failed = false;
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(owner_->get_logger(),
      "Failed to call on play action pre-callback on '" << message->topic_name <<
      "' topic. \nError: " << e.what());
  }

  bool message_published = false;
  if (!pre_callbacks_failed) {
    try {
      switch (action_interface_type) {
        case rosbag2_cpp::ActionInterfaceType::SendGoalEvent:
          action_client->async_send_goal_request(type_erased_service_event);
          break;
        case rosbag2_cpp::ActionInterfaceType::CancelGoalEvent:
          action_client->async_send_cancel_request(type_erased_service_event);
          break;
        case rosbag2_cpp::ActionInterfaceType::GetResultEvent:
          action_client->async_send_result_request(type_erased_service_event);
          break;
        // Never go here
        case rosbag2_cpp::ActionInterfaceType::Feedback:
        case rosbag2_cpp::ActionInterfaceType::Status:
        default:
          throw std::logic_error("Wrong action interface type.");
      }
      message_published = true;
    } catch (const std::exception & e) {
      RCLCPP_ERROR_STREAM(
        owner_->get_logger(), "Failed to send action request for '" <<
          action_client->get_action_name() << "' action. \nError: " << e.what());
    }
  }

  try {
    // Calling on play action post-callbacks
    run_play_msg_post_callbacks(message);
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(owner_->get_logger(),
      "Failed to call on play action post-callback on '" << message->topic_name <<
      "' topic. \nError: " << e.what());
  }

  return message_published;
}

bool PlayerImpl::publish_message(rosbag2_storage::SerializedBagMessageSharedPtr message)
{
  auto pub_iter = publishers_.find(message->topic_name);
  if (pub_iter != publishers_.end()) {
    return publish_message_by_player_publisher(pub_iter->second, message);
  }

  // Try to publish message as service request
  auto client_iter = service_clients_.find(message->topic_name);
  if (play_options_.publish_service_requests && client_iter != service_clients_.end()) {
    return publish_message_by_player_service_client(client_iter->second, message);
  }

  // Try to publish message as action request
  auto action_interface_type = rosbag2_cpp::get_action_interface_type(message->topic_name);
  if (action_interface_type != rosbag2_cpp::ActionInterfaceType::Unknown) {
    if (action_interface_type == rosbag2_cpp::ActionInterfaceType::Feedback ||
      action_interface_type == rosbag2_cpp::ActionInterfaceType::Status)
    {
      // Ignore messages for feedback and status
      RCLCPP_DEBUG_STREAM(owner_->get_logger(),
        "Ignoring feedback/status message for action '" <<
        rosbag2_cpp::action_interface_name_to_action_name(message->topic_name) << "'");
      return true;
    }

    auto action_name = rosbag2_cpp::action_interface_name_to_action_name(message->topic_name);
    auto action_client_iter = action_clients_.find(action_name);
    if (action_client_iter != action_clients_.end()) {
      return publish_message_by_play_action_client(action_client_iter->second,
          action_interface_type, message);
    } else {
      // Ignored action message
      RCLCPP_DEBUG_STREAM(owner_->get_logger(),
        "Ignoring messages for filtered action '" <<
        rosbag2_cpp::action_interface_name_to_action_name(message->topic_name) << "'");
      return true;
    }
  }

  RCUTILS_LOG_WARN_ONCE_NAMED(
    ROSBAG2_TRANSPORT_PACKAGE_NAME,
    "Publisher for topic '%s' not found", message->topic_name.c_str());

  return false;
}

void PlayerImpl::add_key_callback(
  KeyboardHandler::KeyCode key,
  const std::function<void()> & cb,
  const std::string & op_name)
{
  if (keyboard_handler_) {
    std::string key_str = enum_key_code_to_str(key);
    if (key == KeyboardHandler::KeyCode::UNKNOWN) {
      RCLCPP_ERROR_STREAM(
        owner_->get_logger(),
        "Invalid key binding " << key_str << " for " << op_name);
      throw std::invalid_argument("Invalid key binding.");
    }
    keyboard_callbacks_.push_back(
      keyboard_handler_->add_key_press_callback(
        [cb](KeyboardHandler::KeyCode /*key_code*/,
        KeyboardHandler::KeyModifiers /*key_modifiers*/) {cb();},
        key));
    // show instructions
    RCLCPP_INFO_STREAM(owner_->get_logger(), "Press " << key_str << " for " << op_name);
  }
}

void PlayerImpl::add_keyboard_callbacks()
{
  // skip if disabled, or if every key would control something that /clock owns
  if (play_options_.disable_keyboard_controls || play_options_.use_sim_time) {
    return;
  }
  RCLCPP_INFO_STREAM(owner_->get_logger(), "Adding keyboard callbacks.");
  // Add keybindings
  // Note: Use upper level public API from owner class for callbacks to facilitate unit tests
  add_key_callback(
    play_options_.pause_resume_toggle_key,
    [this]() {owner_->toggle_paused();},
    "Pause/Resume"
  );
  add_key_callback(
    play_options_.play_next_key,
    [this]() {owner_->play_next();},
    "Play Next Message"
  );
  add_key_callback(
    play_options_.increase_rate_key,
    [this]() {owner_->set_rate(get_rate() + 0.1);},
    "Increase Rate 10%"
  );
  add_key_callback(
    play_options_.decrease_rate_key,
    [this]() {owner_->set_rate(get_rate() - 0.1);},
    "Decrease Rate 10%"
  );
}

void PlayerImpl::create_control_services()
{
  // Note: Use upper level public API from owner class for callbacks to facilitate unit tests
  srv_pause_ = owner_->create_service<rosbag2_interfaces::srv::Pause>(
    "~/pause",
    [this](
      rosbag2_interfaces::srv::Pause::Request::ConstSharedPtr,
      rosbag2_interfaces::srv::Pause::Response::SharedPtr)
    {
      owner_->pause();
    });
  srv_resume_ = owner_->create_service<rosbag2_interfaces::srv::Resume>(
    "~/resume",
    [this](
      rosbag2_interfaces::srv::Resume::Request::ConstSharedPtr request,
      rosbag2_interfaces::srv::Resume::Response::SharedPtr response)
    {
      using ResumeRequest = rosbag2_interfaces::srv::Resume::Request;
      using ResumeResponse = rosbag2_interfaces::srv::Resume::Response;

      switch (request->resume_mode) {
        case ResumeRequest::RESUME_MODE_NODE_TIME:
          break;
        case ResumeRequest::RESUME_MODE_PUBLISH_TIME:
        case ResumeRequest::RESUME_MODE_RECEIVE_TIME:
          response->return_code = ResumeResponse::RETURN_CODE_INVALID_RESUME_MODE;
          response->error_string =
          "Resume modes publish_time and receive_time are not supported by player.";
          return;
        default:
          response->return_code = ResumeResponse::RETURN_CODE_INVALID_RESUME_MODE;
          response->error_string = "Invalid resume_mode for Resume request.";
          return;
      }
      if (!request->tracking_topic_name.empty()) {
        response->return_code = ResumeResponse::RETURN_CODE_INVALID_TRACKING_TOPIC;
        response->error_string = "tracking_topic_name is not supported by player Resume service.";
        return;
      }
      owner_->resume();
    });
  srv_toggle_paused_ = owner_->create_service<rosbag2_interfaces::srv::TogglePaused>(
    "~/toggle_paused",
    [this](
      rosbag2_interfaces::srv::TogglePaused::Request::ConstSharedPtr,
      rosbag2_interfaces::srv::TogglePaused::Response::SharedPtr)
    {
      owner_->toggle_paused();
    });
  srv_is_paused_ = owner_->create_service<rosbag2_interfaces::srv::IsPaused>(
    "~/is_paused",
    [this](
      rosbag2_interfaces::srv::IsPaused::Request::ConstSharedPtr,
      rosbag2_interfaces::srv::IsPaused::Response::SharedPtr response)
    {
      response->paused = owner_->is_paused();
    });
  srv_get_rate_ = owner_->create_service<rosbag2_interfaces::srv::GetRate>(
    "~/get_rate",
    [this](
      rosbag2_interfaces::srv::GetRate::Request::ConstSharedPtr,
      rosbag2_interfaces::srv::GetRate::Response::SharedPtr response)
    {
      response->rate = owner_->get_rate();
    });
  srv_set_rate_ = owner_->create_service<rosbag2_interfaces::srv::SetRate>(
    "~/set_rate",
    [this](
      rosbag2_interfaces::srv::SetRate::Request::ConstSharedPtr request,
      rosbag2_interfaces::srv::SetRate::Response::SharedPtr response)
    {
      response->success = owner_->set_rate(request->rate);
    });
  srv_play_ = owner_->create_service<rosbag2_interfaces::srv::Play>(
    "~/play",
    [this](
      rosbag2_interfaces::srv::Play::Request::ConstSharedPtr request,
      rosbag2_interfaces::srv::Play::Response::SharedPtr response)
    {
      play_options_.start_offset = rclcpp::Time(request->start_offset).nanoseconds();
      play_options_.playback_duration = rclcpp::Duration(request->playback_duration);
      play_options_.playback_until_timestamp =
      rclcpp::Time(request->playback_until_timestamp).nanoseconds();
      configure_play_until_timestamp();
      response->success = owner_->play();
    });
  srv_play_next_ = owner_->create_service<rosbag2_interfaces::srv::PlayNext>(
    "~/play_next",
    [this](
      rosbag2_interfaces::srv::PlayNext::Request::ConstSharedPtr,
      rosbag2_interfaces::srv::PlayNext::Response::SharedPtr response)
    {
      response->success = owner_->play_next();
    });
  srv_burst_ = owner_->create_service<rosbag2_interfaces::srv::Burst>(
    "~/burst",
    [this](
      rosbag2_interfaces::srv::Burst::Request::ConstSharedPtr request,
      rosbag2_interfaces::srv::Burst::Response::SharedPtr response)
    {
      response->actually_burst = owner_->burst(request->num_messages);
    });
  srv_seek_ = owner_->create_service<rosbag2_interfaces::srv::Seek>(
    "~/seek",
    [this](
      rosbag2_interfaces::srv::Seek::Request::ConstSharedPtr request,
      rosbag2_interfaces::srv::Seek::Response::SharedPtr response)
    {
      owner_->seek(rclcpp::Time(request->time).nanoseconds());
      response->success = !play_options_.use_sim_time;
    });
  srv_stop_ = owner_->create_service<rosbag2_interfaces::srv::Stop>(
    "~/stop",
    [this](
      rosbag2_interfaces::srv::Stop::Request::ConstSharedPtr/* request */,
      rosbag2_interfaces::srv::Stop::Response::SharedPtr response)
    {
      if (!is_in_playback_) {
        RCLCPP_WARN(owner_->get_logger(),
           "Received Stop request while not in playback. Ignoring request.");
        set_service_error(response, "Player is already stopped.");
      } else {
        try {
          owner_->stop();
          set_service_success(response);
        } catch (const std::exception & e) {
          RCLCPP_ERROR(owner_->get_logger(), "Error during Stop request: %s", e.what());
          set_service_error(response, e.what());
        }
      }
    });
}

void PlayerImpl::configure_play_until_timestamp()
{
  if (play_options_.playback_duration >= rclcpp::Duration(0, 0) ||
    play_options_.playback_until_timestamp >= rcutils_time_point_value_t{0})
  {
    // Handling special case when playback_duration = 0
    auto play_until_from_duration = (play_options_.playback_duration == rclcpp::Duration(0, 0)) ?
      0 : starting_time_ + play_options_.playback_duration.nanoseconds();

    play_until_timestamp_ =
      std::max(play_until_from_duration, play_options_.playback_until_timestamp);
  } else {
    play_until_timestamp_ = -1;
  }
}

inline bool PlayerImpl::shall_stop_at_timestamp(
  const rcutils_time_point_value_t & msg_timestamp) const
{
  if ((play_until_timestamp_ > -1 && msg_timestamp > play_until_timestamp_) ||
    play_until_timestamp_ == 0)
  {
    return true;
  } else {
    return false;
  }
}

void PlayerImpl::publish_clock_update()
{
  publish_clock_update(rclcpp::Time(clock_->now()));
}

void PlayerImpl::publish_clock_update(const rclcpp::Time & time)
{
  if (clock_publisher_->can_loan_messages()) {
    auto loaned_timestamp{clock_publisher_->borrow_loaned_message()};
    loaned_timestamp.get().clock = time;
    clock_publisher_->publish(std::move(loaned_timestamp));
  } else {
    rosgraph_msgs::msg::Clock timestamp;
    timestamp.clock = time;
    clock_publisher_->publish(timestamp);
  }
}

std::vector<rosbag2_storage::StorageOptions> PlayerImpl::get_all_storage_options()
{
  return readers_->get_all_storage_options();
}

const rosbag2_transport::PlayOptions & PlayerImpl::get_play_options()
{
  return play_options_;
}

///////////////////////////////
// Player public interface

Player::Player(const rclcpp::NodeOptions & node_options)
: Player("rosbag2_player", node_options)
{
  RCLCPP_WARN(this->get_logger(),
    "The rosbag2_transport::Player composable node is deprecated."
    " Please use rosbag2::Player instead");
}

Player::Player(const std::string & node_name, const rclcpp::NodeOptions & node_options)
: rclcpp::Node(node_name, node_options)
{
  rosbag2_storage::StorageOptions storage_options = get_storage_options_from_node_params(*this);
  PlayOptions play_options = get_play_options_from_node_params(*this);

  std::shared_ptr<KeyboardHandler> keyboard_handler;
  if (!play_options.disable_keyboard_controls) {
    keyboard_handler = std::make_shared<KeyboardHandler>();
  }

  auto reader = ReaderWriterFactory::make_reader(storage_options);

  std::vector<reader_storage_options_pair_t> readers_with_options{};
  readers_with_options.emplace_back(std::move(reader), storage_options);
  pimpl_ = std::make_unique<PlayerImpl>(
    this, std::move(readers_with_options), keyboard_handler, play_options);
  pimpl_->play();
}

Player::Player(
  const rosbag2_storage::StorageOptions & storage_options,
  const rosbag2_transport::PlayOptions & play_options,
  const std::string & node_name,
  const rclcpp::NodeOptions & node_options)
: Player(std::vector{storage_options}, play_options, node_name, node_options)
{}

Player::Player(
  const std::vector<rosbag2_storage::StorageOptions> & storage_options,
  const rosbag2_transport::PlayOptions & play_options,
  const std::string & node_name,
  const rclcpp::NodeOptions & node_options)
: rclcpp::Node(
    node_name,
    rclcpp::NodeOptions(node_options).arguments(play_options.topic_remapping_options))
{
  std::shared_ptr<KeyboardHandler> keyboard_handler;
  if (!play_options.disable_keyboard_controls) {
    keyboard_handler = std::make_shared<KeyboardHandler>();
  }

  std::vector<reader_storage_options_pair_t> readers_with_options{};
  for (const auto & options : storage_options) {
    readers_with_options.emplace_back(ReaderWriterFactory::make_reader(options), options);
  }
  pimpl_ = std::make_unique<PlayerImpl>(
    this, std::move(readers_with_options), keyboard_handler, play_options);
}

Player::Player(
  std::unique_ptr<rosbag2_cpp::Reader> reader,
  const rosbag2_storage::StorageOptions & storage_options,
  const rosbag2_transport::PlayOptions & play_options,
  const std::string & node_name,
  const rclcpp::NodeOptions & node_options)
: Player(std::move(reader),
    play_options.disable_keyboard_controls ? nullptr : std::make_shared<KeyboardHandler>(),
    storage_options, play_options, node_name, node_options)
{}

Player::Player(
  std::unique_ptr<rosbag2_cpp::Reader> reader,
  std::shared_ptr<KeyboardHandler> keyboard_handler,
  const rosbag2_storage::StorageOptions & storage_options,
  const rosbag2_transport::PlayOptions & play_options,
  const std::string & node_name,
  const rclcpp::NodeOptions & node_options)
: rclcpp::Node(
    node_name,
    rclcpp::NodeOptions(node_options).arguments(play_options.topic_remapping_options))
{
  std::vector<reader_storage_options_pair_t> readers_with_options{};
  readers_with_options.emplace_back(std::move(reader), storage_options);
  pimpl_ = std::make_unique<PlayerImpl>(
    this, std::move(readers_with_options), keyboard_handler, play_options);
}

Player::Player(
  std::vector<reader_storage_options_pair_t> && readers_with_options,
  const rosbag2_transport::PlayOptions & play_options,
  const std::string & node_name,
  const rclcpp::NodeOptions & node_options)
: Player(
    std::move(readers_with_options),
    play_options.disable_keyboard_controls ? nullptr : std::make_shared<KeyboardHandler>(),
    play_options,
    node_name,
    node_options)
{}

Player::Player(
  std::vector<reader_storage_options_pair_t> && readers_with_options,
  std::shared_ptr<KeyboardHandler> keyboard_handler,
  const rosbag2_transport::PlayOptions & play_options,
  const std::string & node_name,
  const rclcpp::NodeOptions & node_options)
: rclcpp::Node(
    node_name,
    rclcpp::NodeOptions(node_options).arguments(play_options.topic_remapping_options)),
  pimpl_(std::make_unique<PlayerImpl>(
      this, std::move(readers_with_options), std::move(keyboard_handler), play_options))
{}

Player::~Player() = default;


bool Player::play()
{
  return pimpl_->play();
}

bool Player::wait_for_playback_to_finish(std::chrono::duration<double> timeout)
{
  return pimpl_->wait_for_playback_to_finish(timeout);
}

void Player::stop()
{
  pimpl_->stop();
}

void Player::pause()
{
  pimpl_->pause();
}

void Player::resume()
{
  pimpl_->resume();
}

void Player::toggle_paused()
{
  pimpl_->toggle_paused();
}

bool Player::is_paused() const
{
  return pimpl_->is_paused();
}

rcutils_time_point_value_t Player::get_starting_time() const
{
  return pimpl_->get_starting_time();
}

rcutils_duration_value_t Player::get_playback_duration() const
{
  return pimpl_->get_playback_duration();
}

double Player::get_rate() const
{
  return pimpl_->get_rate();
}

bool Player::set_rate(double rate)
{
  return pimpl_->set_rate(rate);
}

bool Player::play_next()
{
  return pimpl_->play_next();
}

size_t Player::burst(const size_t num_messages)
{
  return pimpl_->burst(num_messages);
}

void Player::seek(rcutils_time_point_value_t time_point)
{
  pimpl_->seek(time_point);
}

Player::callback_handle_t Player::add_on_play_message_pre_callback(
  const play_msg_callback_t & callback)
{
  return pimpl_->add_on_play_message_pre_callback(callback);
}

Player::callback_handle_t Player::add_on_play_message_post_callback(
  const play_msg_callback_t & callback)
{
  return pimpl_->add_on_play_message_post_callback(callback);
}

void Player::delete_on_play_message_callback(const Player::callback_handle_t & handle)
{
  pimpl_->delete_on_play_message_callback(handle);
}

bool Player::wait_for_sent_service_requests_to_finish(
  const std::string & service_name, std::chrono::duration<double> timeout)
{
  return pimpl_->wait_for_sent_service_requests_to_finish(service_name, timeout);
}

std::unordered_map<std::string, std::shared_ptr<rclcpp::GenericPublisher>> Player::get_publishers()
{
  return pimpl_->get_publishers();
}

std::unordered_map<std::string,
  std::shared_ptr<rclcpp::GenericClient>> Player::get_service_clients()
{
  return pimpl_->get_service_clients();
}

std::unordered_map<std::string, std::shared_ptr<rclcpp_action::GenericClient>>
Player::get_action_clients()
{
  return pimpl_->get_action_clients();
}

bool
Player::is_goal_handle_in_processing(
  std::string action_name,
  const rclcpp_action::GoalUUID & goal_id)
{
  return pimpl_->goal_handle_in_process(action_name, goal_id);
}
rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr Player::get_clock_publisher()
{
  return pimpl_->get_clock_publisher();
}

bool Player::wait_for_playback_to_start(std::chrono::duration<double> timeout)
{
  return pimpl_->wait_for_playback_to_start(timeout);
}

size_t Player::get_number_of_registered_on_play_msg_pre_callbacks()
{
  return pimpl_->get_number_of_registered_on_play_msg_pre_callbacks();
}

size_t Player::get_number_of_registered_on_play_msg_post_callbacks()
{
  return pimpl_->get_number_of_registered_on_play_msg_post_callbacks();
}

std::vector<rosbag2_storage::StorageOptions> Player::get_all_storage_options()
{
  return pimpl_->get_all_storage_options();
}

const rosbag2_transport::PlayOptions & Player::get_play_options()
{
  return pimpl_->get_play_options();
}

}  // namespace rosbag2_transport

#include "rclcpp_components/register_node_macro.hpp"

namespace rclcpp_components
{
// Create the deprecated rosbag2_transport::Player component without the deprecated
// Player(const rclcpp::NodeOptions &) constructor, which the generic NodeFactoryTemplate uses.
// The specialization keeps the class_loader name used to look up the component.
template<>
class NodeFactoryTemplate<rosbag2_transport::Player>: public NodeFactory
{
public:
  NodeInstanceWrapper create_node_instance(const rclcpp::NodeOptions & options) override
  {
    auto node = std::make_shared<rosbag2_transport::Player>("rosbag2_player", options);
    RCLCPP_WARN(node->get_logger(),
      "The rosbag2_transport::Player composable node is deprecated."
      " Please use rosbag2::Player instead");
    return NodeInstanceWrapper(
      node, std::bind(&rosbag2_transport::Player::get_node_base_interface, node));
  }
};
}  // namespace rclcpp_components

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be
// discoverable when its library is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rosbag2_transport::Player)
