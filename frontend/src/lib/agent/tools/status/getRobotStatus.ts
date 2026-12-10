import { z } from 'zod';
import type { AgentToolDefinition } from '../types';

export const getRobotStatus: AgentToolDefinition = {
  name: 'get_robot_status',
  category: 'status',
  description:
    "Get the robot's current system status: battery percentage, voltage and charging state, plus CPU, GPU, memory, temperatures, disk, fan, and compute power draw. Use for questions like \"what's the battery level?\", \"is the robot charging?\", \"how hot is the robot?\", \"system status\", \"how much memory is free?\".",
  schema: z.object({}),
  readOnly: true,
  handler: async (context) => {
    if (!context.isOnline) return 'Error: Robot is not connected.';
    const diag = context.getDiagnostics();
    const battery = context.getBatteryState();

    const lines: string[] = [];

    if (battery && (battery.present || battery.percentage > 0 || battery.voltage > 0)) {
      const parts: string[] = [];
      if (battery.percentage > 0) {
        parts.push(`${Math.round(battery.percentage * 100)}%`);
      }
      const statusLabel =
        battery.power_supply_status === 1
          ? 'charging'
          : battery.power_supply_status === 2
            ? 'discharging'
            : battery.power_supply_status === 3
              ? 'not charging'
              : battery.power_supply_status === 4
                ? 'full'
                : null;
      if (statusLabel) parts.push(statusLabel);
      if (battery.voltage > 0) parts.push(`${battery.voltage.toFixed(1)}V`);
      if (Math.abs(battery.current) > 0.01) parts.push(`${battery.current.toFixed(1)}A`);
      if (parts.length > 0) lines.push(`Battery: ${parts.join(', ')}`);
    }

    if (!diag) {
      if (lines.length > 0) return `Robot Status:\n${lines.join('\n')}`;
      return 'Error: Diagnostics data not available. The robot may not be publishing diagnostics yet.';
    }

    if (diag.power.currentTotal > 0) {
      lines.push(
        `Compute power: ${(diag.power.currentTotal / 1000).toFixed(1)}W current, ${(diag.power.averageTotal / 1000).toFixed(1)}W average`
      );
    }

    if (diag.cpus.length > 0) {
      const avgCpu = diag.cpus.reduce((sum, c) => sum + c.usage, 0) / diag.cpus.length;
      lines.push(`CPU: ${avgCpu.toFixed(0)}% average across ${diag.cpus.length} cores`);
    }

    if (diag.gpu.usage !== undefined) {
      lines.push(`GPU: ${diag.gpu.usage.toFixed(0)}%`);
    }

    if (diag.memory.ram.total > 0) {
      const usedPct = ((diag.memory.ram.used / diag.memory.ram.total) * 100).toFixed(0);
      lines.push(
        `RAM: ${diag.memory.ram.used.toFixed(1)}/${diag.memory.ram.total.toFixed(1)} GB (${usedPct}%)`
      );
    }

    const temps = Object.entries(diag.temperatures)
      .filter(([, v]) => v > -256)
      .map(([k, v]) => `${k}: ${v.toFixed(0)}°C`);
    if (temps.length > 0) {
      lines.push(`Temperatures: ${temps.join(', ')}`);
    }

    if (diag.fan.speed.length > 0 && diag.fan.speed[0] > 0) {
      lines.push(`Fan: ${diag.fan.speed[0].toFixed(0)}%`);
    }

    if (diag.disk.total > 0) {
      const diskPct = ((diag.disk.used / diag.disk.total) * 100).toFixed(0);
      lines.push(
        `Disk: ${diag.disk.used.toFixed(1)}/${diag.disk.total.toFixed(1)} GB (${diskPct}%)`
      );
    }

    if (diag.board.uptime && diag.board.uptime !== 'N/A') {
      lines.push(`Uptime: ${diag.board.uptime}`);
    }

    return lines.length > 0
      ? `Robot Status:\n${lines.join('\n')}`
      : 'Diagnostics data is available but contains no readable values.';
  },
};
