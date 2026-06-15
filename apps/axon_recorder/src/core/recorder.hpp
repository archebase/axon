// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#ifndef AXON_RECORDER_HPP
#define AXON_RECORDER_HPP

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "../config/task_config.hpp"
#include "../http/http_callback_client.hpp"
#include "../http/http_server.hpp"
#include "../plugin/plugin_loader.hpp"
#include "../state/state_machine.hpp"
#include "disk_usage_monitor.hpp"
#include "latency_monitor.hpp"
#include "recording_session.hpp"
#include "schema_resolver.hpp"
#include "worker_thread_pool.hpp"

namespace axon {
namespace recorder {

// Forward declaration
class WsRpcClient;

/**
 * Message data structure for SPSC queue
 * Uses unique_ptr for zero-copy ownership transfer
 */
struct QueuedMessage {
  std::string topic_name;
  std::string message_type;
  uint64_t timestamp_ns = 0;
  std::vector<uint8_t> data;

  QueuedMessage() = default;

  QueuedMessage(
    const char* topic, const uint8_t* msg_data, size_t msg_size, const char* type, uint64_t ts
  )
      : topic_name(topic)
      , message_type(type)
      , timestamp_ns(ts)
      , data(msg_data, msg_data + msg_size) {}

  // Move-only for efficiency
  QueuedMessage(const QueuedMessage&) = delete;
  QueuedMessage& operator=(const QueuedMessage&) = delete;
  QueuedMessage(QueuedMessage&&) = default;
  QueuedMessage& operator=(QueuedMessage&&) = default;
};

/**
 * Subscription configuration
 */
struct SubscriptionConfig {
  std::string topic_name;
  std::string message_type;

  // Batch writing configuration
  size_t batch_size = 1;        // Number of messages to batch before writing (1 = immediate)
  int flush_interval_ms = 100;  // Maximum time to wait before flushing (ms)
  size_t qos_depth = 10;        // ROS middleware subscription history depth

  // Depth compression configuration
  struct DepthCompression {
    bool enabled = false;
    std::string level = "medium";  // fast, medium, max
  } depth_compression;

  // Optional ROS QoS overrides. Empty fields keep the middleware default.
  RosQosConfig qos;

  // Required subscriptions cannot be removed from the resolved topic set and
  // must pass topic policy validation.
  bool required = false;

  // Regex selector expanded from middleware topic discovery before recording
  // starts. Exact topic_name subscriptions keep static priority.
  std::string topic_regex;
};

struct DiscoveredTopicInfo {
  std::string topic_name;
  std::vector<std::string> message_types;
};

struct ResolvedTopicConfig {
  std::string topic_name;
  std::string message_type;
  std::string source = "static";
  bool required = false;
  RosQosConfig qos;
  SubscriptionConfig subscription;
};

/**
 * Dataset configuration
 */
struct DatasetConfig {
  std::string path;
  std::string mode = "append";                                          // "create" or "append"
  std::string stats_file_path = "/axon/recording/recorder_stats.json";  // Stats output file
};

/**
 * Disk usage limits for recorder-managed local storage.
 *
 * The monitor sums files under the recording output path and upload backlog
 * paths, then compares that usage against warn/hard thresholds. Per-task
 * size uses the active MCAP writer's byte counter.
 */
struct DiskUsageConfig {
  bool enabled = true;
  double warn_usage_gb = 80.0;
  double hard_limit_gb = 100.0;
  double max_task_size_gb = 0.0;  // 0 disables per-task limit
  double physical_safety_margin_gb = 2.0;
  int physical_check_interval_ms = 1000;
  double physical_check_interval_gb = 0.5;
  bool cleanup_enabled = false;
  double cleanup_target_gb = 80.0;
  int cleanup_min_age_sec = 3600;
  bool cleanup_upload_backlog = false;
};

/**
 * Mixed-topic writer batching configuration.
 */
struct WriterBatchConfig {
  bool enabled = false;
  size_t max_messages = 256;
  size_t max_bytes = 8 * 1024 * 1024;
  int flush_interval_ms = 10;
  size_t queue_capacity = 8192;
};

struct TopicPolicyConfig {
  std::vector<std::string> allow_exact;
  std::vector<std::string> allow_regex;
  std::vector<std::string> deny_exact;
  std::vector<std::string> deny_regex;

  bool has_allow_rules() const {
    return !allow_exact.empty() || !allow_regex.empty();
  }

  bool empty() const {
    return allow_exact.empty() && allow_regex.empty() && deny_exact.empty() && deny_regex.empty();
  }
};

/**
 * Recording configuration
 */
struct RecordingConfig {
  // Backward-compatible alias for disk_usage.hard_limit_gb.
  double max_disk_usage_gb = 100.0;
  DiskUsageConfig disk_usage;
  std::string profile = "ros2";
  std::string compression = "zstd";
  WriterBatchConfig writer_batch;
  TopicPolicyConfig topic_policy;
  // Compression preset used by recorder YAML/CLI (applies to both zstd and lz4).
  // 0=Default, 1=Fastest, 2=Fast, 3=Default, 4=Slow, >=5=Slowest.
  // NOT the native zstd/lz4 1-19 / 1-12 range.
  int compression_level = 3;

  // Schema resolution: directories to search for .msg files
  // Each path should be a share directory (e.g., /opt/ros/humble/share)
  // Supports both ROS1 and ROS2 package layouts
  std::vector<std::string> schema_search_paths;

  /// Subtract cumulative recorder pause duration (steady_clock) from each
  /// message timestamp used for MCAP log/publish. Disable when ROS stamps do
  /// not track wall pause (e.g. sim), or to keep raw receive-time stamps.
  bool subtract_pause_duration_from_timestamps = true;

  /// If true, bump each topic's MCAP log/publish time forward so they never
  /// decrease within a topic (reduces playback backward skips after pause
  /// compensation).
  bool enforce_monotonic_timestamps_per_topic = false;

  /// Generate the fast-parse JSON sidecar after MCAP close. MCAP metadata
  /// injection remains enabled when this is false.
  bool sidecar_json_enabled = true;
  /// Sidecar generation mode: "always" preserves legacy behavior, "transient"
  /// keeps compatibility while marking the sidecar as derived, and "none"
  /// disables sidecar JSON output.
  std::string sidecar_generation_mode = "always";
};

/**
 * S3 upload configuration for edge uploader
 */
struct S3Config {
  std::string endpoint_url;          // S3-compatible endpoint (empty for AWS S3)
  std::string bucket;                // Bucket name (required when upload enabled)
  std::string region = "us-east-1";  // AWS region
  bool use_ssl = true;
  bool verify_ssl = true;
};

/**
 * Retry configuration for uploads
 */
struct RetryConfig {
  int max_retries = 5;
  int initial_delay_ms = 1000;
  int max_delay_ms = 300000;
  double exponential_base = 2.0;
  bool jitter = true;
};

struct UploadPolicyFilterSet {
  std::vector<std::string> include_exact;
  std::vector<std::string> include_regex;
  std::vector<std::string> exclude_exact;
  std::vector<std::string> exclude_regex;

  bool empty() const {
    return include_exact.empty() && include_regex.empty() && exclude_exact.empty() &&
           exclude_regex.empty();
  }
};

struct UploadPolicyTriggerConfig {
  bool on_task_complete = true;
  double min_file_size_mb = 0.0;
  int interval_sec = 0;
};

struct UploadPolicyRuleConfig {
  std::string name;
  int priority = 0;
  UploadPolicyFilterSet topics;
  UploadPolicyFilterSet message_types;
  UploadPolicyTriggerConfig trigger;
  double bandwidth_limit_mbps = 0.0;
};

struct UploadPolicyConfig {
  bool enabled = false;
  bool dry_run = false;
  std::string staging_dir = "/var/lib/axon/transfer/staging";
  int staging_cleanup_age_hours = 168;
  int staging_cleanup_interval_ms = 3600000;
  std::vector<UploadPolicyRuleConfig> rules;
};

/**
 * Edge upload configuration
 */
struct UploadConfig {
  bool enabled = false;
  S3Config s3;
  RetryConfig retry;
  UploadPolicyConfig policy;
  int num_workers = 2;
  std::string state_db_path = "/axon/transfer/transfer_state.db";
  bool delete_after_upload = true;
  std::string failed_uploads_dir = "/axon/transfer/failed_uploads/";
  double warn_pending_gb = 8.0;
  double alert_pending_gb = 20.0;
};

/**
 * Logging configuration
 */
struct LoggingConfig {
  // Console sink
  bool console_enabled = true;
  bool console_colors = true;
  std::string console_level = "info";  // debug, info, warn, error, fatal

  // File sink
  bool file_enabled = false;
  std::string file_level = "debug";
  std::string file_directory = "/var/log/axon";
  std::string file_pattern = "axon_%Y%m%d_%H%M%S.log";
  std::string file_format = "json";  // json or text
  size_t rotation_size_mb = 100;
  size_t max_files = 10;
  bool rotate_at_midnight = true;
};

/**
 * RPC mode enumeration
 */
enum class RpcMode { HTTP_SERVER, WS_CLIENT };

/**
 * WebSocket RPC client configuration
 */
struct WsClientConfig {
  std::string url;                            // WebSocket server URL (e.g., ws://keystone:8090/rpc)
  std::string auth_token = "";                // Optional JWT token for handshake
  std::string auth_token_file = "";           // Optional token file; preferred over auth_token
  int reconnect_initial_delay_ms = 1000;      // Initial reconnect delay
  double reconnect_backoff_multiplier = 2.0;  // Backoff multiplier
  int reconnect_max_delay_ms = 60000;         // Maximum reconnect delay
  double reconnect_jitter_factor = 0.2;       // Jitter factor for reconnection
  int ping_interval_ms = 30000;               // Ping interval for keepalive
  int ping_timeout_ms = 10000;                // Pong wait timeout before reconnect
  bool time_gap_check_enabled = true;         // Compare Keystone message time with local time
  int64_t time_gap_warning_threshold_ms = 1000;
  int64_t time_gap_critical_threshold_ms = 5000;
  int64_t time_gap_max_round_trip_ms = 2000;
  int64_t time_gap_stale_after_ms = 60000;
};

/**
 * Optional incident bundle emitted after a completed recording.
 *
 * The bundle is written after the MCAP is finalized, so failures here must not
 * affect the original MCAP. It contains a copy of the MCAP plus a redacted
 * manifest with config, version/runtime context, and diagnostics.
 */
struct IncidentBundleConfig {
  bool enabled = false;
  std::string directory;  // Empty means next to the MCAP file.
};

/**
 * RPC mode configuration (unified for HTTP server and WebSocket client)
 */
struct RpcModeConfig {
  RpcMode mode = RpcMode::HTTP_SERVER;
  WsClientConfig ws_client;
};

/**
 * HTTP RPC server configuration
 */
struct HttpServerConfig {
  std::string host = "0.0.0.0";  // Bind address (0.0.0.0 for all interfaces)
  uint16_t port = 8080;          // Port number
  std::string auth_token = "";   // Authentication token (empty = no authentication required)
  std::string auth_token_file = "";
};

struct SecurityConfig {
  bool strict_local_http = false;
  CallbackAllowlistConfig callback_allowlist;
};

/**
 * Recorder configuration (unified for both axon_recorder and full recording service)
 */
struct RecorderConfig {
  // Basic recorder settings
  std::string output_file = "output.mcap";
  bool output_file_is_explicit = false;  // True if set via CLI or config file
  std::string plugin_path;
  /// When non-empty (from `plugins:` YAML), this is the exclusive ordered plugin list.
  std::vector<std::string> plugin_paths_ordered;
  /// Secondary .so paths used when `plugins:` is not set: load after `plugin_path`.
  std::vector<std::string> auxiliary_plugin_paths;
  std::string plugin_config;  // JSON config string passed to plugin init()
  std::vector<SubscriptionConfig> subscriptions;

  /**
   * Resolved load order: explicit `plugins` list, else [plugin_path] + auxiliary_plugin_paths.
   */
  std::vector<std::string> ordered_plugin_paths() const {
    if (!plugin_paths_ordered.empty()) {
      return plugin_paths_ordered;
    }
    std::vector<std::string> out;
    if (!plugin_path.empty()) {
      out.push_back(plugin_path);
    }
    for (const auto& p : auxiliary_plugin_paths) {
      if (!p.empty()) {
        out.push_back(p);
      }
    }
    return out;
  }

  // Queue configuration
  size_t queue_capacity = 1024;
  size_t num_worker_threads = 1;

  // Extended configuration for full recording service
  DatasetConfig dataset;
  RecordingConfig recording;
  LoggingConfig logging;
  UploadConfig upload;
  IncidentBundleConfig incident_bundle;

  // RPC configuration (HTTP server or WebSocket client mode)
  RpcModeConfig rpc;
  HttpServerConfig http_server;  // Kept for backward compatibility
  SecurityConfig security;
};

/**
 * Main recorder class
 *
 * Manages plugin loading, message subscriptions, SPSC queues, state machine,
 * and recording sessions.
 *
 * Architecture:
 * 1. Load ROS plugin (e.g., ros2_plugin.so)
 * 2. Subscribe to topics via plugin's subscribe() function
 * 3. Plugin callbacks push messages to MPSC queue
 * 4. Worker thread pops messages and writes to MCAP via RecordingSession
 * 5. StateManager manages recording state (IDLE -> READY -> RECORDING -> PAUSED)
 * 6. RecordingSession manages MCAP file lifecycle for each recording task
 */
class AxonRecorder {
public:
  AxonRecorder();
  ~AxonRecorder();

  // Non-copyable, non-movable
  AxonRecorder(const AxonRecorder&) = delete;
  AxonRecorder& operator=(const AxonRecorder&) = delete;

  /**
   * Initialize recorder with configuration
   *
   * @param config Recorder configuration
   * @return true on success, false on failure
   */
  bool initialize(const RecorderConfig& config);

  /**
   * Start recording
   *
   * Uses the process-lifetime plugin, subscribes to topics, starts worker thread.
   *
   * @return true on success, false on failure
   */
  bool start();

  /**
   * Stop recording
   *
   * Stops per-session producers/subscriptions, flushes queue, closes MCAP.
   */
  void stop();

  /**
   * Check if recorder is running
   */
  bool is_running() const;

  /**
   * Request program shutdown (sets global exit flag)
   * Called by HTTP RPC server when /rpc/quit is invoked
   */
  void request_shutdown();

  /**
   * Set shutdown callback function
   * Called by HTTP RPC server to request program exit
   */
  using ShutdownCallback = std::function<void()>;
  void set_shutdown_callback(ShutdownCallback callback);

  /**
   * Get shutdown callback (for HTTP server)
   */
  ShutdownCallback get_shutdown_callback() const;

  /**
   * Get current recorder state
   */
  RecorderState get_state() const;

  /**
   * Get current recorder state as string
   */
  std::string get_state_string() const;

  /**
   * Transition to a new state
   *
   * @param to Target state
   * @param error_msg Output error message if transition fails
   * @return true if transition was successful
   */
  bool transition_to(RecorderState to, std::string& error_msg);

  /**
   * Set task configuration for metadata injection
   * Must be called before start() to enable metadata
   */
  bool set_task_config(const TaskConfig& config);

  /**
   * Get task configuration (if set)
   * @return Pointer to task config, or nullptr if not set
   */
  const TaskConfig* get_task_config() const;

  /**
   * Get the current recording session (for testing/monitoring)
   */
  RecordingSession* get_recording_session();

  /**
   * Get last error message
   */
  std::string get_last_error() const;

  /**
   * Start HTTP RPC server
   *
   * @param host Host address to bind to (default: "0.0.0.0")
   * @param port Port number to listen on (default: 8080)
   * @return true on success, false on failure
   */
  bool start_http_server(const std::string& host = "0.0.0.0", uint16_t port = 8080);

  /**
   * Stop HTTP RPC server
   */
  void stop_http_server();

  /**
   * Check if HTTP server is running
   */
  bool is_http_server_running() const;

  /**
   * Start WebSocket RPC client (connects to keystone server)
   *
   * @param config WebSocket client configuration
   * @return true on success, false on failure
   */
  bool start_ws_rpc_client(const WsClientConfig& config);

  /**
   * Stop WebSocket RPC client
   */
  void stop_ws_rpc_client();

  /**
   * Check if WebSocket RPC client is running
   */
  bool is_ws_rpc_client_running() const;

  /**
   * Get statistics
   */
  struct Statistics {
    uint64_t messages_received;
    uint64_t messages_written;
    uint64_t messages_dropped;
    uint64_t bytes_written;
    uint64_t bytes_received;
    double receive_rate_mbps;
    double write_rate_mbps;
    // Elapsed time of the current recording session in seconds.
    // 0.0 when no session is open (idle / between sessions).
    double duration_sec;
  };
  Statistics get_statistics() const;

  /**
   * Message callback from plugin (public for C callback wrapper)
   * Called from plugin thread, pushes to queue.
   *
   * v1.0/v1.1 path: the recorder copies `message_data` into a pool-backed
   * buffer before returning. `message_data` lifetime need only span the call.
   */
  void on_message(
    const char* topic_name, const uint8_t* message_data, size_t message_size,
    const char* message_type, uint64_t timestamp
  );

  /**
   * v1.2 zero-copy message callback.
   *
   * The plugin transfers ownership of the buffer to the recorder; the
   * recorder retains `message_data` in the worker queue and invokes
   * `release_fn(release_opaque)` exactly once after it is done processing
   * (post-write or on drop). `release_fn` may be nullptr, in which case
   * this function falls back to copy semantics (for plugins that advertise
   * v1.2 but emit occasional borrowed buffers).
   */
  void on_message_v2(
    const char* topic_name, const uint8_t* message_data, size_t message_size,
    const char* message_type, uint64_t timestamp, void (*release_fn)(void*), void* release_opaque
  );

private:
  /**
   * Message handler callback for WorkerThreadPool
   * Called by per-topic worker threads to process messages
   */
  bool message_handler(
    const std::string& topic, const std::string& message_type, int64_t timestamp_ns,
    const uint8_t* data, size_t data_size, uint32_t sequence
  );

  /**
   * Latency-aware message handler callback for WorkerThreadPool
   * Called by per-topic worker threads with full timing information
   */
  bool latency_message_handler(
    const std::string& topic, const std::string& message_type, int64_t timestamp_ns,
    const uint8_t* data, size_t data_size, uint32_t sequence, uint64_t publish_time_ns,
    uint64_t receive_time_ns, uint64_t enqueue_time_ns, uint64_t dequeue_time_ns
  );
  size_t latency_batch_message_handler(
    const std::vector<WorkerThreadPool::BatchMessageView>& messages
  );

  /**
   * Handle state transition callbacks
   */
  void on_state_transition(RecorderState from, RecorderState to);

  /**
   * Register schemas and channels for subscriptions
   */
  bool register_topics();

  /**
   * Setup subscriptions via plugin
   */
  bool setup_subscriptions();

  /**
   * Build per-session subscriptions by applying task-scoped overrides.
   */
  std::optional<std::vector<SubscriptionConfig>> build_session_subscriptions();

  nlohmann::json list_resolved_topics_json() const;
  bool subscribe_topic_from_rpc(const nlohmann::json& params, nlohmann::json& result);
  bool unsubscribe_topic_from_rpc(const nlohmann::json& params, nlohmann::json& result);
  nlohmann::json topic_policy_status_json() const;

  /**
   * Subscriptions active for the current recording session.
   */
  const std::vector<SubscriptionConfig>& active_subscriptions() const;

  /**
   * Load and initialize middleware plugin for the recorder process lifetime.
   */
  bool ensure_plugin_loaded();

  /**
   * First loaded plugin whose middleware is not UDP (ROS1/ROS2 recorder).
   */
  const AxonPluginDescriptor* get_ros_plugin_descriptor(std::string* out_name = nullptr) const;

  /**
   * UDP plugin descriptor when the UDP middleware library is loaded.
   */
  const AxonPluginDescriptor* get_udp_plugin_descriptor() const;

  /**
   * Final middleware shutdown for recorder destruction.
   */
  void shutdown_plugins();

  /**
   * Get subscription configuration for a topic
   */
  const SubscriptionConfig* get_subscription_config(const std::string& topic_name) const;
  const SubscriptionConfig* find_config_subscription(const std::string& topic_name) const;
  std::optional<std::vector<DiscoveredTopicInfo>> discover_topics(
    std::string* error_msg = nullptr
  ) const;
  std::optional<std::string> discover_topic_message_type(
    const std::string& topic_name, std::string* error_msg = nullptr
  ) const;
  bool topic_allowed_by_policy_locked(const std::string& topic_name, std::string* reason) const;
  bool validate_required_topics_allowed_by_policy_locked(std::string* error_msg) const;
  bool reset_pending_resolved_topics_locked(const TaskConfig& config, std::string* error_msg);
  void sync_task_topics_from_resolved_locked();
  nlohmann::json resolved_topics_json_locked() const;
  nlohmann::json topic_policy_status_json_locked() const;

  /**
   * Pause/resume helpers that keep the recorded timeline contiguous.
   */
  RpcCallbacks make_rpc_callbacks();
  bool clear_task_config();
  bool cancel_current_recording();
  bool discard_recording_artifacts(const std::string& output_path, const std::string& sidecar_path);
  nlohmann::json get_log_levels_json() const;
  bool set_log_levels_from_rpc(const nlohmann::json& params, nlohmann::json& result);
  bool pause_recording();
  bool resume_recording();
  void reset_pause_tracking();
  void mark_pause_started();
  void mark_pause_finished();
  uint64_t current_pause_offset_ns() const;
  uint64_t adjust_message_timestamp(uint64_t timestamp_ns) const;
  void reset_topic_monotonic_timestamps();
  uint64_t apply_monotonic_timestamp_for_topic(const std::string& topic, uint64_t stamp_ns);

  /**
   * Disk usage guard helpers.
   */
  DiskUsageLimitConfig make_disk_usage_limits() const;
  std::vector<DiskUsagePathConfig> make_disk_usage_paths() const;
  DiskUsageSnapshot collect_disk_usage_snapshot(uint64_t current_task_bytes = 0) const;
  nlohmann::json get_disk_usage_status_json() const;
  nlohmann::json get_keystone_time_gap_status_json() const;
  nlohmann::json get_metadata_status_json() const;
  nlohmann::json build_incident_diagnostic_snapshot() const;
  void maybe_create_incident_bundle(const std::string& output_path);
  bool ensure_disk_capacity_before_start(const std::string& output_file);
  bool ensure_disk_capacity_before_write(size_t next_write_bytes);
  bool ensure_disk_capacity_before_write_batch(uint64_t next_write_bytes);
  bool maybe_cleanup_disk_usage(
    const std::string& active_output_path, DiskUsageSnapshot& snapshot
  ) const;
  void log_disk_warning_once(const DiskUsageSnapshot& snapshot);
  void trip_disk_hard_limit(const DiskUsageSnapshot& snapshot);

  /**
   * Convert ABI status to string
   */
  static const char* status_to_string(AxonStatus status);

  /**
   * Helper to set error message (with mutex lock)
   */
  void set_error_helper(const std::string& error);

  /**
   * Report a message drop event to the console log.
   * Rate-limited per topic to avoid flooding during sustained back-pressure.
   * Designed as a standalone function for easy future extension
   * (e.g., broadcasting via WebSocket, escalating to error events).
   *
   * @param topic Topic name where the drop occurred
   * @param message_type ROS message type (e.g., "sensor_msgs::msg::Image")
   * @param total_dropped Cumulative drop count for this topic in the current session
   */
  void report_message_drop(
    const std::string& topic, const std::string& message_type, uint64_t total_dropped
  );

  RecorderConfig config_;
  PluginLoader plugin_loader_;
  /// Config file / CLI plugin path order → middleware names (e.g. ROS2, UDP).
  std::vector<std::string> plugin_startup_order_;
  /// Per-plugin init succeeded; cleared when a legacy full `stop()` runs in-session.
  std::unordered_map<std::string, bool> plugin_init_ok_;
  bool plugins_shutting_down_ = false;

  // Schema resolver for populating MCAP schema definitions from .msg files
  std::unique_ptr<SchemaResolver> schema_resolver_;

  // State machine for recording lifecycle management
  StateManager state_manager_;

  // Recording session manages MCAP file lifecycle
  std::unique_ptr<RecordingSession> recording_session_;

  // Task configuration for metadata injection
  std::optional<TaskConfig> task_config_;

  // Subscriptions resolved for the active session, including task QoS overrides.
  std::vector<SubscriptionConfig> current_session_subscriptions_;
  bool current_session_subscriptions_initialized_ = false;

  // Pending topic set that can be adjusted while a task is READY. It freezes
  // into current_session_subscriptions_ when begin/start transitions to RECORDING.
  bool pending_resolved_topics_initialized_ = false;
  std::vector<ResolvedTopicConfig> pending_resolved_topics_;

  // Worker thread pool manages per-topic workers
  // Use unique_ptr with placement new for late initialization with custom config
  std::unique_ptr<WorkerThreadPool> worker_pool_;

  // Latency monitor for end-to-end latency tracking
  std::shared_ptr<LatencyMonitor> latency_monitor_;

  std::atomic<bool> running_;

  // HTTP RPC server
  std::unique_ptr<HttpServer> http_server_;

  // WebSocket RPC client (for keystone connection)
  std::unique_ptr<WsRpcClient> ws_rpc_client_;
  net::io_context ws_ioc_;
  std::thread ws_thread_;

  // HTTP callback client for sending start/finish notifications
  std::shared_ptr<HttpCallbackClient> http_callback_client_;

  // Shutdown callback (set by main program)
  ShutdownCallback shutdown_callback_;

  // Error handling
  mutable std::mutex error_mutex_;
  std::string last_error_;

  // Mutex for protecting task_config_, worker_pool_, recording_session_ from concurrent access
  mutable std::mutex recorder_mutex_;

  uint64_t last_session_final_file_size_ = 0;
  double last_session_active_duration_sec_ = 0.0;
  std::chrono::system_clock::time_point last_session_close_time_;
  std::string last_session_output_path_;
  bool last_session_sidecar_enabled_ = true;
  std::string last_session_sidecar_generation_mode_ = "always";
  bool last_session_sidecar_generated_ = false;
  std::string last_session_sidecar_path_;
  std::string last_session_checksum_;
  WorkerThreadPool::WriterBatchStatsSnapshot last_session_writer_batch_stats_;
  std::string last_session_writer_health_state_ = "normal";
  std::string last_session_writer_stall_state_ = "normal";
  bool last_session_writer_stall_suspected_ = false;
  bool last_session_incident_bundle_enabled_ = false;
  bool last_session_incident_bundle_created_ = false;
  std::string last_session_incident_bundle_path_;
  std::string last_session_incident_bundle_error_;
  std::atomic<bool> cancel_in_progress_{false};

  mutable std::mutex pause_time_mutex_;
  std::optional<std::chrono::steady_clock::time_point> pause_started_at_;
  std::atomic<uint64_t> total_pause_offset_ns_{0};

  /// Last MCAP log time written per topic (session-local) for optional monotonic fix.
  mutable std::mutex topic_monotonic_mutex_;
  std::unordered_map<std::string, uint64_t> last_written_log_time_ns_by_topic_;

  mutable std::mutex disk_usage_mutex_;
  std::chrono::steady_clock::time_point last_disk_check_time_{};
  uint64_t last_disk_sample_task_bytes_ = 0;
  DiskUsageSnapshot last_disk_usage_snapshot_;
  std::atomic<bool> disk_warn_logged_{false};
  std::atomic<bool> disk_hard_limit_reached_{false};
  std::atomic<uint64_t> disk_task_bytes_budget_{0};

  // Per-topic rate limiting state for drop reporting
  struct DropReportState {
    std::chrono::steady_clock::time_point last_report_time;
    uint64_t suppressed_count = 0;  // Drops unreported since last log line
  };
  std::mutex drop_report_mutex_;
  std::unordered_map<std::string, DropReportState> drop_report_states_;

  // QoS monitoring state (bandwidth utilization)
  mutable std::mutex qos_mutex_;
  mutable std::chrono::steady_clock::time_point last_rate_calc_time_;
  mutable uint64_t last_bytes_received_ = 0;
  mutable uint64_t last_bytes_written_ = 0;
};

}  // namespace recorder
}  // namespace axon

#endif  // AXON_RECORDER_HPP
