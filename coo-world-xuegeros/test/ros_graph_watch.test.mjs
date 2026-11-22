import assert from 'node:assert/strict';
import test from 'node:test';

import { RosGraphWatch } from '../src/ros_graph_watch.js';

const graph = ({ scan = true, map = true, rviz = false } = {}) => ({
  ok: true,
  nodes: rviz ? [{ name: '/visualization/rviz2' }] : [],
  topics: [
    { name: '/scan', publishers: scan ? [{ node: '/lidar' }] : [] },
    { name: '/odom', publishers: [{ node: '/car' }] },
    ...(map ? [{ name: '/map', publishers: [{ node: '/slam' }] }] : []),
  ],
});

test('ROS graph changes need two samples and use the observed topic priority', () => {
  const notices = [];
  const watch = new RosGraphWatch('', notice => notices.push(notice));
  watch.observe(graph());
  watch.observe(graph());
  watch.observe(graph({ scan: false }));
  watch.observe(graph());
  assert.equal(notices.length, 0, 'startup and a single discovery gap stay silent');
  watch.observe(graph({ scan: false }));
  watch.observe(graph({ scan: false }));
  watch.observe(graph({ scan: false }));
  assert.deepEqual(notices.map(({ meta, trigger }) => ({ meta, trigger })), [{
    meta: { kind: 'publisher_presence', changes: [{ topic: '/scan', has_publisher: false }] },
    trigger: 'flush',
  }]);
  watch.observe(graph({ map: false, rviz: true }));
  watch.observe(graph({ map: false, rviz: true }));
  assert.deepEqual(notices.slice(1).map(({ meta, trigger }) => ({ meta, trigger })), [
    { meta: { kind: 'publisher_presence', changes: [
      { topic: '/scan', has_publisher: true }, { topic: '/map', has_publisher: false },
    ] }, trigger: 'debounce' },
    { meta: { kind: 'rviz_visibility', visible: true }, trigger: 'piggyback' },
  ]);
});

test('graph outages do not imply publisher or RViz loss', () => {
  const notices = [];
  const watch = new RosGraphWatch('', notice => notices.push(notice));
  watch.observe(graph({ rviz: true }));
  watch.observe(graph({ rviz: true }));
  watch.observe(graph({ scan: false }));
  watch.observe(undefined);
  watch.observe({ ok: false });
  watch.observe(graph({ scan: false }));
  watch.observe(graph({ rviz: true }));
  assert.deepEqual(notices.map(({ meta, trigger }) => ({ meta, trigger })), [
    { meta: { kind: 'graph_availability', available: false }, trigger: 'debounce' },
    { meta: { kind: 'graph_availability', available: true }, trigger: 'debounce' },
  ]);
});
