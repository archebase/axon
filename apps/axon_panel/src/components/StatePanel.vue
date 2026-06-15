<template>
  <div class="panel">
    <h3>Statistics</h3>

    <div v-if="taskConfig" class="task-info">
      <h4>Task Configuration</h4>
      <div class="info-grid">
        <div class="info-item">
          <span class="key">Task ID:</span>
          <span class="value">{{ taskConfig.task_id }}</span>
        </div>
        <div class="info-item">
          <span class="key">Device ID:</span>
          <span class="value">{{ taskConfig.device_id }}</span>
        </div>
        <div v-if="taskConfig.scene" class="info-item">
          <span class="key">Scene:</span>
          <span class="value">{{ taskConfig.scene }}</span>
        </div>
        <div v-if="taskConfig.factory" class="info-item">
          <span class="key">Factory:</span>
          <span class="value">{{ taskConfig.factory }}</span>
        </div>
        <div v-if="taskConfig.topics" class="info-item full-width">
          <span class="key">Topics:</span>
          <div class="topics-list">
            <span v-for="topic in taskConfig.topics" :key="topic" class="topic-tag">
              {{ topic }}
            </span>
          </div>
        </div>
      </div>
    </div>

    <div v-if="resolvedTopics.length || hasTopicPolicyDiagnostics" class="resolved-topics">
      <div class="section-heading">
        <h4>Resolved Topics</h4>
        <span v-if="resolvedTopics.length" class="count-badge">
          {{ resolvedTopics.length }}
        </span>
      </div>

      <div v-if="resolvedTopics.length" class="resolved-topic-list">
        <div v-for="topic in resolvedTopics" :key="topic.key" class="resolved-topic-row">
          <div class="topic-main">
            <span class="topic-name">{{ topic.topic }}</span>
            <span v-if="topic.required" class="required-badge">required</span>
          </div>
          <div class="topic-meta">
            <span>{{ topic.messageType }}</span>
            <span class="source-badge">{{ topic.source }}</span>
          </div>
        </div>
      </div>
      <p v-else class="empty-note">No resolved topics reported.</p>

      <div v-if="hasTopicPolicyDiagnostics" class="topic-policy">
        <div class="policy-summary">
          <span class="key">Policy:</span>
          <span :class="['policy-state', topicPolicyEnabled ? 'enabled' : 'disabled']">
            {{ topicPolicyEnabled ? 'enabled' : 'disabled' }}
          </span>
          <span v-if="topicPolicyAllowMode" class="policy-mode">
            {{ topicPolicyAllowMode }}
          </span>
        </div>

        <div v-if="excludedTopics.length" class="policy-group">
          <div class="policy-title">Excluded Topics</div>
          <div v-for="topic in excludedTopics" :key="topic.key" class="policy-topic-row">
            <span class="topic-name">{{ topic.topic }}</span>
            <span class="policy-reason">{{ topic.reason }}</span>
          </div>
        </div>

        <div v-if="regexSubscriptions.length" class="policy-group">
          <div class="policy-title">Regex Subscriptions</div>
          <div v-for="item in regexSubscriptions" :key="item.key" class="policy-topic-row">
            <span class="topic-name">{{ item.pattern }}</span>
            <span class="policy-reason">{{ item.messageType }}</span>
          </div>
        </div>
      </div>
    </div>

    <div v-if="stats" class="stats">
      <h4>Recording Statistics</h4>
      <div class="stats-grid">
        <div class="stat-item">
          <div class="stat-value">{{ formatNumber(stats.messages_received) }}</div>
          <div class="stat-label">Received</div>
        </div>
        <div class="stat-item">
          <div class="stat-value">{{ formatNumber(stats.messages_written) }}</div>
          <div class="stat-label">Written</div>
        </div>
        <div class="stat-item">
          <div class="stat-value">{{ formatNumber(stats.messages_dropped) }}</div>
          <div class="stat-label">Dropped</div>
        </div>
        <div class="stat-item">
          <div class="stat-value">{{ formatBytes(stats.bytes_written) }}</div>
          <div class="stat-label">Size</div>
        </div>
        <div class="stat-item">
          <div class="stat-value">{{ formatMbps(stats.receive_rate_mbps) }}</div>
          <div class="stat-label">Recv Rate</div>
        </div>
        <div class="stat-item">
          <div class="stat-value">{{ formatMbps(stats.write_rate_mbps) }}</div>
          <div class="stat-label">Write Rate</div>
        </div>
      </div>
    </div>

    <div v-if="writerHealth" class="writer-health">
      <div class="section-heading">
        <h4>Writer Health</h4>
        <span :class="['health-badge', getStateClass(writerHealth.state)]">
          {{ formatState(writerHealth.state) }}
        </span>
      </div>

      <p v-if="writerHealth.suppressed_reason" class="empty-note">
        {{ writerHealth.suppressed_reason }}
      </p>

      <div class="health-grid">
        <div v-for="card in writerHealthCards" :key="card.key" :class="['health-card', getStateClass(card.state)]">
          <div class="health-card-header">
            <span>{{ card.title }}</span>
            <span :class="['metric-state', getStateClass(card.state)]">
              {{ formatState(card.state) }}
            </span>
          </div>
          <div class="health-card-body">
            <div v-for="row in card.rows" :key="row.label" class="metric-row">
              <span class="metric-label">{{ row.label }}</span>
              <span class="metric-value">{{ row.value }}</span>
            </div>
          </div>
        </div>
      </div>

      <div v-if="writerPressureTopics.length" class="pressure-topics">
        <div class="policy-title">Pressure Topics</div>
        <div v-for="topic in writerPressureTopics" :key="topic.key" class="pressure-topic-row">
          <div>
            <span class="topic-name">{{ topic.topic }}</span>
            <span :class="['metric-state', getStateClass(topic.state)]">
              {{ formatState(topic.state) }}
            </span>
          </div>
          <div class="pressure-topic-meta">
            <span>{{ topic.depth }} / {{ topic.capacity }}</span>
            <span>{{ topic.utilization }}</span>
            <span>drop {{ topic.dropped }}</span>
          </div>
        </div>
      </div>
    </div>

    <div v-if="stats && stats.queue_depths" class="queue-stats">
      <h4>Queue Depth Monitoring</h4>
      <div class="queue-list">
        <div v-for="(info, topic) in stats.queue_depths" :key="topic" class="queue-item">
          <div class="queue-name">{{ topic }}</div>
          <div class="queue-bar-container">
            <div class="queue-bar" :style="{ width: Math.min(info.utilization, 100) + '%' }"
                 :class="getUtilizationClass(info.utilization)"></div>
          </div>
          <div class="queue-info">
            <span>{{ info.depth }} / {{ info.capacity }}</span>
            <span class="utilization">{{ info.utilization.toFixed(1) }}%</span>
          </div>
        </div>
      </div>
    </div>

    <button @click="$emit('refresh')" class="refresh-btn">
      ⟳ Refresh
    </button>
  </div>
</template>

<script setup>
import { computed } from 'vue'

const props = defineProps({
  state: String,
  taskConfig: Object,
  stats: Object
})

defineEmits(['refresh'])

const resolvedTopics = computed(() => {
  const topics = Array.isArray(props.stats?.resolved_topics) ? props.stats.resolved_topics : []
  return topics.map((topic, index) => ({
    key: `${topic.topic || index}:${topic.message_type || ''}:${topic.source || ''}`,
    topic: topic.topic || '(unnamed topic)',
    messageType: topic.message_type || 'unknown type',
    source: topic.source || 'unknown',
    required: Boolean(topic.required)
  }))
})

const topicPolicy = computed(() => props.stats?.resolved_topic_policy || null)
const topicPolicyEnabled = computed(() => Boolean(topicPolicy.value?.enabled))
const topicPolicyAllowMode = computed(() => topicPolicy.value?.allow_mode || '')

const excludedTopics = computed(() => {
  const topics = Array.isArray(topicPolicy.value?.excluded_topics)
    ? topicPolicy.value.excluded_topics
    : []
  return topics.map((topic, index) => ({
    key: `${topic.topic || index}:${topic.reason || ''}`,
    topic: topic.topic || '(unnamed topic)',
    reason: topic.reason || 'excluded by topic policy'
  }))
})

const regexSubscriptions = computed(() => {
  const subscriptions = Array.isArray(topicPolicy.value?.regex_subscriptions)
    ? topicPolicy.value.regex_subscriptions
    : []
  return subscriptions.map((item, index) => ({
    key: `${item.topic_regex || index}:${item.message_type || ''}`,
    pattern: item.topic_regex || '(empty regex)',
    messageType: item.message_type || 'type discovered at runtime'
  }))
})

const hasTopicPolicyDiagnostics = computed(() => {
  return topicPolicy.value !== null &&
    (topicPolicyEnabled.value || excludedTopics.value.length > 0 || regexSubscriptions.value.length > 0)
})

const writerHealth = computed(() => props.stats?.writer_health || null)

const writerHealthCards = computed(() => {
  if (!writerHealth.value) {
    return []
  }

  const queuePressure = writerHealth.value.queue_pressure || {}
  const drops = writerHealth.value.drops || {}
  const writerQueue = writerHealth.value.writer_queue || {}
  const writerStall = writerHealth.value.writer_stall || {}

  return [
    {
      key: 'queue-pressure',
      title: 'Queue Pressure',
      state: queuePressure.state,
      rows: [
        { label: 'Max queue', value: formatPercent(queuePressure.max_utilization_percent) },
        {
          label: 'Warn / crit',
          value: `${formatPercent(queuePressure.warning_threshold_percent)} / ${formatPercent(queuePressure.critical_threshold_percent)}`
        }
      ]
    },
    {
      key: 'drops',
      title: 'Drops',
      state: drops.state,
      rows: [
        { label: 'Total', value: formatNumber(drops.total) },
        { label: 'Rate', value: `${formatDecimal(drops.drop_rate_per_sec)} /s` },
        { label: 'Ratio', value: formatRatio(drops.drop_ratio) }
      ]
    },
    {
      key: 'writer-queue',
      title: 'Writer Queue',
      state: writerQueue.state,
      rows: [
        { label: 'Depth', value: `${formatNumber(writerQueue.queue_depth)} / ${formatNumber(writerQueue.queue_capacity)}` },
        { label: 'Utilization', value: formatPercent(writerQueue.utilization_percent) },
        { label: 'Overflows', value: formatNumber(writerQueue.queue_overflows) }
      ]
    },
    {
      key: 'writer-stall',
      title: 'Writer Stall',
      state: writerStall.state,
      rows: [
        { label: 'Max write', value: formatDurationMs(writerStall.max_write_duration_ms) },
        { label: 'Partial failures', value: formatNumber(writerStall.partial_failures) },
        { label: 'Written', value: formatNumber(writerStall.messages_written) }
      ]
    }
  ]
})

const writerPressureTopics = computed(() => {
  const topics = Array.isArray(writerHealth.value?.queue_pressure?.topics)
    ? writerHealth.value.queue_pressure.topics
    : []
  return topics.map((topic, index) => ({
    key: `${topic.topic || index}:${topic.state || ''}`,
    topic: topic.topic || '(unnamed topic)',
    state: topic.state || 'normal',
    depth: formatNumber(topic.queue_depth),
    capacity: formatNumber(topic.queue_capacity),
    utilization: formatPercent(topic.utilization_percent),
    dropped: formatNumber(topic.dropped)
  }))
})

function formatNumber(num) {
  return new Intl.NumberFormat().format(num || 0)
}

function formatDecimal(value, digits = 2) {
  return Number(value || 0).toFixed(digits)
}

function formatPercent(value, digits = 1) {
  return `${formatDecimal(value, digits)}%`
}

function formatRatio(value) {
  return `${formatDecimal((value || 0) * 100, 2)}%`
}

function formatDurationMs(value) {
  const ms = Number(value || 0)
  if (ms >= 1000) {
    return `${(ms / 1000).toFixed(2)} s`
  }
  return `${ms.toFixed(1)} ms`
}

function formatState(state) {
  return state || 'normal'
}

function getStateClass(state) {
  if (state === 'critical') return 'state-critical'
  if (state === 'warning') return 'state-warning'
  if (state === 'normal') return 'state-normal'
  return 'state-inactive'
}

function formatBytes(bytes) {
  if (bytes === 0 || bytes === undefined) return '0 B'
  const k = 1024
  const sizes = ['B', 'KB', 'MB', 'GB', 'TB']
  const i = Math.floor(Math.log(bytes) / Math.log(k))
  return parseFloat((bytes / Math.pow(k, i)).toFixed(2)) + ' ' + sizes[i]
}

function formatMbps(mbps) {
  if (mbps === undefined || mbps === 0) return '0 MB/s'
  if (mbps >= 1000) {
    return mbps.toFixed(1) + ' GB/s'
  }
  return mbps.toFixed(1) + ' MB/s'
}

function getUtilizationClass(utilization) {
  if (utilization >= 90) return 'utilization-high'
  if (utilization >= 70) return 'utilization-medium'
  return 'utilization-low'
}
</script>

<style scoped>
.panel {
  background: var(--surface-color);
  border-radius: 8px;
  padding: 1.5rem;
  box-shadow: 0 10px 30px rgba(7, 51, 140, 0.08);
  border: 1px solid rgba(7, 51, 140, 0.08);
}

h3, h4 {
  margin: 0 0 1rem 0;
  font-weight: 600;
  color: var(--primary-color);
}

h4 {
  font-size: 0.95rem;
  margin-top: 1rem;
}

.task-info, .stats, .resolved-topics, .writer-health {
  margin-top: 1rem;
  padding-top: 1rem;
  border-top: 1px solid rgba(7, 51, 140, 0.15);
}

.info-grid {
  display: grid;
  grid-template-columns: auto 1fr;
  gap: 0.75rem;
  align-items: center;
}

.info-item {
  display: contents;
}

.info-item.full-width {
  grid-column: 1 / -1;
  display: block;
}

.key {
  font-weight: 500;
  color: var(--text-secondary);
  font-size: 0.875rem;
}

.value {
  color: var(--text-primary);
  font-family: monospace;
  font-size: 0.875rem;
  word-break: break-all;
}

.topics-list {
  display: flex;
  flex-wrap: wrap;
  gap: 0.5rem;
  margin-top: 0.5rem;
}

.topic-tag {
  background: rgba(7, 51, 140, 0.08);
  color: var(--primary-color);
  padding: 0.25rem 0.5rem;
  border-radius: 4px;
  font-family: monospace;
  font-size: 0.75rem;
}

.section-heading {
  display: flex;
  justify-content: space-between;
  align-items: center;
  gap: 0.75rem;
}

.section-heading h4 {
  margin: 0;
}

.count-badge {
  background: rgba(7, 51, 140, 0.08);
  color: var(--primary-color);
  border: 1px solid rgba(7, 51, 140, 0.16);
  border-radius: 999px;
  padding: 0.15rem 0.5rem;
  font-size: 0.72rem;
  font-weight: 700;
}

.resolved-topic-list, .topic-policy {
  display: flex;
  flex-direction: column;
  gap: 0.6rem;
  margin-top: 0.75rem;
}

.resolved-topic-row {
  background: rgba(7, 51, 140, 0.04);
  border: 1px solid rgba(7, 51, 140, 0.08);
  border-radius: 6px;
  padding: 0.65rem 0.75rem;
}

.topic-main, .topic-meta, .policy-summary, .policy-topic-row {
  display: flex;
  align-items: center;
  gap: 0.5rem;
}

.topic-main, .policy-topic-row {
  justify-content: space-between;
}

.topic-name {
  color: var(--text-primary);
  font-family: monospace;
  font-size: 0.8rem;
  min-width: 0;
  overflow-wrap: anywhere;
}

.topic-meta {
  margin-top: 0.35rem;
  color: var(--text-secondary);
  font-family: monospace;
  font-size: 0.72rem;
  flex-wrap: wrap;
}

.required-badge, .source-badge, .policy-state, .policy-mode {
  border-radius: 999px;
  padding: 0.15rem 0.45rem;
  font-size: 0.68rem;
  font-weight: 700;
  white-space: nowrap;
}

.required-badge {
  background: rgba(217, 119, 6, 0.12);
  color: var(--highlight-color);
}

.source-badge, .policy-mode {
  background: rgba(7, 157, 217, 0.12);
  color: var(--secondary-color);
}

.policy-state.enabled {
  background: rgba(16, 185, 129, 0.12);
  color: var(--success-color);
}

.policy-state.disabled {
  background: rgba(100, 116, 139, 0.12);
  color: var(--neutral-color);
}

.policy-group {
  background: rgba(7, 51, 140, 0.04);
  border-radius: 6px;
  padding: 0.65rem 0.75rem;
}

.policy-title {
  color: var(--text-secondary);
  font-size: 0.74rem;
  font-weight: 700;
  margin-bottom: 0.45rem;
  text-transform: uppercase;
}

.policy-topic-row + .policy-topic-row {
  margin-top: 0.4rem;
}

.policy-reason {
  color: var(--text-secondary);
  font-size: 0.72rem;
  text-align: right;
  overflow-wrap: anywhere;
}

.empty-note {
  color: var(--text-secondary);
  font-size: 0.8rem;
  margin: 0.75rem 0 0;
}

.stats-grid {
  display: grid;
  grid-template-columns: repeat(2, 1fr);
  gap: 1rem;
}

.stat-item {
  background: rgba(7, 51, 140, 0.04);
  padding: 1rem;
  border-radius: 6px;
  text-align: center;
}

.stat-value {
  font-size: 1.25rem;
  font-weight: 700;
  color: var(--primary-color);
  margin-bottom: 0.25rem;
}

.stat-label {
  font-size: 0.75rem;
  color: var(--text-secondary);
  text-transform: uppercase;
}

.health-badge, .metric-state {
  border-radius: 999px;
  padding: 0.15rem 0.5rem;
  font-size: 0.68rem;
  font-weight: 700;
  text-transform: uppercase;
  white-space: nowrap;
}

.health-badge.state-normal,
.metric-state.state-normal {
  background: rgba(16, 185, 129, 0.12);
  color: var(--success-color);
}

.health-badge.state-warning,
.metric-state.state-warning {
  background: rgba(245, 158, 11, 0.14);
  color: var(--warning-color);
}

.health-badge.state-critical,
.metric-state.state-critical {
  background: rgba(239, 68, 68, 0.12);
  color: var(--error-color);
}

.health-badge.state-inactive,
.metric-state.state-inactive {
  background: rgba(100, 116, 139, 0.12);
  color: var(--neutral-color);
}

.health-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 0.75rem;
  margin-top: 0.75rem;
}

.health-card {
  background: rgba(7, 51, 140, 0.04);
  border: 1px solid rgba(7, 51, 140, 0.08);
  border-radius: 6px;
  padding: 0.75rem;
}

.health-card.state-warning {
  border-color: rgba(245, 158, 11, 0.24);
}

.health-card.state-critical {
  border-color: rgba(239, 68, 68, 0.24);
}

.health-card-header {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 0.5rem;
  color: var(--text-primary);
  font-size: 0.78rem;
  font-weight: 700;
}

.health-card-body {
  display: flex;
  flex-direction: column;
  gap: 0.4rem;
  margin-top: 0.65rem;
}

.metric-row, .pressure-topic-meta {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 0.5rem;
  color: var(--text-secondary);
  font-size: 0.74rem;
}

.metric-value {
  color: var(--text-primary);
  font-family: monospace;
  text-align: right;
  white-space: nowrap;
}

.pressure-topics {
  background: rgba(7, 51, 140, 0.04);
  border-radius: 6px;
  margin-top: 0.75rem;
  padding: 0.65rem 0.75rem;
}

.pressure-topic-row + .pressure-topic-row {
  margin-top: 0.55rem;
}

.pressure-topic-row > div:first-child {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 0.5rem;
}

.pressure-topic-meta {
  flex-wrap: wrap;
  justify-content: flex-start;
  margin-top: 0.35rem;
  font-family: monospace;
}

.queue-stats {
  margin-top: 1rem;
  padding-top: 1rem;
  border-top: 1px solid rgba(7, 51, 140, 0.15);
}

.queue-list {
  display: flex;
  flex-direction: column;
  gap: 0.75rem;
  margin-top: 0.75rem;
}

.queue-item {
  background: rgba(7, 51, 140, 0.04);
  padding: 0.75rem;
  border-radius: 6px;
}

.queue-name {
  font-family: monospace;
  font-size: 0.8rem;
  color: var(--text-primary);
  margin-bottom: 0.5rem;
  word-break: break-all;
}

.queue-bar-container {
  width: 100%;
  height: 8px;
  background: rgba(7, 51, 140, 0.1);
  border-radius: 4px;
  overflow: hidden;
  margin-bottom: 0.5rem;
}

.queue-bar {
  height: 100%;
  border-radius: 4px;
  transition: width 0.3s ease;
}

.queue-bar.utilization-low {
  background: #4caf50;
}

.queue-bar.utilization-medium {
  background: #ff9800;
}

.queue-bar.utilization-high {
  background: #f44336;
}

.queue-info {
  display: flex;
  justify-content: space-between;
  font-size: 0.75rem;
  color: var(--text-secondary);
}

.utilization {
  font-weight: 600;
}

.refresh-btn {
  margin-top: 1rem;
  width: 100%;
  padding: 0.75rem;
  background: rgba(7, 51, 140, 0.08);
  border: 1px solid rgba(7, 51, 140, 0.2);
  color: var(--primary-color);
  border-radius: 6px;
  cursor: pointer;
  font-weight: 500;
  transition: all 0.2s;
}

.refresh-btn:hover {
  background: rgba(7, 51, 140, 0.12);
}

/* Mobile responsive */
@media (max-width: 768px) {
  .panel {
    padding: 1rem;
  }

  h3, h4 {
    font-size: 1rem;
    margin-bottom: 0.875rem;
  }

  .info-grid {
    grid-template-columns: 1fr;
    gap: 0.5rem;
  }

  .key, .value {
    font-size: 0.8rem;
  }

  .stats-grid {
    grid-template-columns: repeat(2, 1fr);
    gap: 0.75rem;
  }

  .health-grid {
    grid-template-columns: 1fr;
  }

  .stat-item {
    padding: 0.75rem;
  }

  .stat-value {
    font-size: 1.1rem;
  }

  .stat-label {
    font-size: 0.7rem;
  }

  .topic-tag {
    font-size: 0.7rem;
    padding: 0.2rem 0.4rem;
  }

  .topic-main, .policy-topic-row {
    align-items: flex-start;
    flex-direction: column;
    gap: 0.35rem;
  }

  .policy-reason {
    text-align: left;
  }

  .refresh-btn {
    padding: 0.875rem;
    font-size: 0.9rem;
    min-height: 48px;
    user-select: none;
    -webkit-tap-highlight-color: transparent;
  }

  .refresh-btn:active {
    transform: scale(0.98);
  }
}
</style>
