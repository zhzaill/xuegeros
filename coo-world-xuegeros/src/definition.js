import { DEFAULTS, ID, LABEL } from './config.js';
import { XuegerosWorld } from './world.js';

export const XUEGEROS = {
  id: ID,
  label: LABEL,
  defaults: () => structuredClone(DEFAULTS),
  preflight: ({ cfg }) => {
    if (!cfg?.robotdUrl) throw new Error('XuegerOS robotdUrl 为空');
    if (!['physical', 'simulation'].includes(cfg?.deployment ?? DEFAULTS.deployment)) {
      throw new Error('XuegerOS deployment 必须是 physical 或 simulation');
    }
    if (cfg?.deployment === 'simulation') {
      const url = new URL(String(cfg?.simulationRobotdUrl || ''));
      if (url.protocol !== 'ws:' || !url.hostname || url.username || url.password || url.hash) {
        throw new Error('XuegerOS simulationRobotdUrl 必须是 ws://<host>:<port>/...');
      }
    }
  },
  describe: {
    tools: [
      { name: 'xuegeros_control', summary: '读取或保存中控与小脑参数' },
      { name: 'xuegeros_interfaces', summary: '读取全部仿真接口' },
      { name: 'xuegeros_observe', summary: '读取状态、扇区与最近事件' },
      { name: 'xuegeros_propose', summary: '只预检，返回限幅距离与可用扇区' },
      { name: 'xuegeros_goal', summary: '直接下发并执行一个有界意图' },
      { name: 'xuegeros_stop', summary: '立即停车' },
      { name: 'xuegeros_look', summary: '单帧视觉问答' },
      { name: 'xuegeros_tour', summary: '房间巡游：开始/停止/读取原始测量' },
      { name: 'xuegeros_map', summary: '真车 SLAM 地图 PNG 或仿真真值图，带元信息' },
      { name: 'xuegeros_screenshot', summary: '仿真工作台链接或真车前视 JPEG，带来源' },
      { name: 'xuegeros_ros', summary: '读取雷达、建图、TF 新鲜度及 ROS 节点和话题' },
      { name: 'xuegeros_source', summary: '只读查看本仓库源码' },
    ],
    events: [
      {
        type: 'xuegeros.motion',
        description: {
          zh: '实时否决或阻塞用 preempt。命令下发失败和巡游或导航结束用 flush。格式错误、预检拒绝和历史回执用 debounce。',
          en: 'Live vetoes and blocks use preempt. Failed dispatches and tour/navigation results use flush. Malformed commands, preflight refusals and replay use debounce.',
        },
        trigger: 'preempt',
      },
      {
        type: 'xuegeros.fault',
        description: {
          zh: '扫描或里程计的新鲜度状态变化。降级用 flush，恢复用 debounce。',
          en: 'Scan/odom freshness transitions. Degradation uses flush, recovery uses debounce.',
        },
        trigger: 'flush',
      },
      {
        type: 'xuegeros.ros_graph',
        description: {
          zh: '真车 ROS 图连续两次确认的变化。雷达或里程计失去发布者用 flush，其他图状态变化用 debounce，RViz 节点可见性用 piggyback。',
          en: 'Confirmed physical ROS graph changes. Loss of scan/odom publishers uses flush, other graph changes use debounce, and RViz visibility uses piggyback.',
        },
        trigger: 'debounce',
      },
    ],
  },
  create: (ctx) => new XuegerosWorld(ctx?.cfg, ctx),
};

export default XUEGEROS;
