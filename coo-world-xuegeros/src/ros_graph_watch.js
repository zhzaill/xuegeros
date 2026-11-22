const POLL_MS = 5000;
const TIMEOUT_MS = 2500;
const WATCHED_TOPICS = ['/scan', '/odom', '/map', '/tf', '/tf_static'];

export class RosGraphWatch {
  constructor(url, notify) {
    this.url = url;
    this.notify = notify;
    this.lifetime = new AbortController();
    this.timer = null;
    this.confirmed = new Map();
    this.pending = new Map();
  }

  start() {
    this.timer = setTimeout(() => void this.poll(), 0);
    this.timer.unref();
  }

  stop() {
    this.lifetime.abort();
    clearTimeout(this.timer);
  }

  async poll() {
    const signal = this.lifetime.signal;
    let graph;
    try {
      const response = await fetch(this.url, {
        redirect: 'error', signal: AbortSignal.any([signal, AbortSignal.timeout(TIMEOUT_MS)]),
      });
      if (response.ok) graph = await response.json();
    } catch {
      // A failed GET is evidence about the graph endpoint only.
    }
    if (signal.aborted) return;
    this.observe(graph);
    this.timer = setTimeout(() => void this.poll(), POLL_MS);
    this.timer.unref();
  }

  // A new value must appear twice in a row before it replaces the baseline.
  changed(key, value) {
    if (this.confirmed.get(key) === value) {
      this.pending.delete(key);
      return false;
    }
    if (this.pending.get(key) !== value) {
      this.pending.set(key, value);
      return false;
    }
    const hadBaseline = this.confirmed.has(key);
    this.pending.delete(key);
    this.confirmed.set(key, value);
    return hadBaseline;
  }

  observe(graph) {
    const available = graph?.ok === true && Array.isArray(graph.nodes) && Array.isArray(graph.topics);
    if (this.changed('graph', available)) {
      this.notify({
        text: `ROS 图接口${available ? '恢复' : '不可用'}。`,
        meta: { kind: 'graph_availability', available },
        trigger: 'debounce',
      });
    }
    if (!available) {
      // An outage cannot confirm a missing publisher or RViz process.
      for (const key of this.pending.keys()) if (key !== 'graph') this.pending.delete(key);
      return;
    }

    const topics = new Map(graph.topics.map(row => [row?.name, row]));
    const changes = [];
    for (const topic of WATCHED_TOPICS) {
      const row = topics.get(topic);
      if (row && !Array.isArray(row.publishers)) {
        this.pending.delete(topic);
        continue;
      }
      const present = Boolean(row?.publishers.length);
      if (this.changed(topic, present)) changes.push({ topic, has_publisher: present });
    }
    if (changes.length) this.notifyPublisherChanges(changes);

    const visible = graph.nodes.some(row =>
      typeof row?.name === 'string' && /(?:^|\/)rviz2?(?:$|_)/i.test(row.name));
    if (this.changed('rviz', visible)) {
      this.notify({
        text: `ROS 图${visible ? '发现' : '未发现'} RViz 节点。`,
        meta: { kind: 'rviz_visibility', visible },
        trigger: 'piggyback',
      });
    }
  }

  notifyPublisherChanges(changes) {
    const urgent = [];
    const routine = [];
    for (const change of changes) {
      const { topic, has_publisher } = change;
      const lostMotionSource = (topic === '/scan' || topic === '/odom') && !has_publisher;
      (lostMotionSource ? urgent : routine).push(change);
    }
    for (const [trigger, group] of [['flush', urgent], ['debounce', routine]]) {
      if (!group.length) continue;
      const details = group.map(({ topic, has_publisher }) =>
        `${topic}${has_publisher ? '再次发现发布者' : '未发现发布者'}`);
      this.notify({
        text: `ROS 图发布者变化：${details.join('，')}。`,
        meta: { kind: 'publisher_presence', changes: group },
        trigger,
      });
    }
  }
}
