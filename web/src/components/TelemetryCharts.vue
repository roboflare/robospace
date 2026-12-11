<script setup lang="ts">
import { onBeforeUnmount, onMounted, ref, watch } from 'vue';
import { storeToRefs } from 'pinia';
import * as echarts from 'echarts/core';
import { LineChart } from 'echarts/charts';
import { GridComponent, LegendComponent, TooltipComponent } from 'echarts/components';
import { CanvasRenderer } from 'echarts/renderers';
import { useSim } from '../stores/sim';

echarts.use([LineChart, GridComponent, LegendComponent, TooltipComponent, CanvasRenderer]);

const sim = useSim();
const { history } = storeToRefs(sim);
const powerElement = ref<HTMLDivElement | null>(null);
const velocityElement = ref<HTMLDivElement | null>(null);

let powerChart: echarts.ECharts | null = null;
let velocityChart: echarts.ECharts | null = null;
let observer: ResizeObserver | null = null;
let lastDraw = 0;

const textStyle = { color: '#8b98ab', fontSize: 10 };
const axisLabel = { color: '#5c6a7d', fontSize: 9 };

function shell(legend: string[], yAxis: unknown[]): echarts.EChartsCoreOption {
  return {
    animation: false,
    grid: { left: 42, right: 42, top: 24, bottom: 16 },
    legend: {
      data: legend,
      top: 0,
      right: 0,
      itemWidth: 8,
      itemHeight: 8,
      textStyle,
    },
    tooltip: {
      trigger: 'axis',
      backgroundColor: '#0f141d',
      borderColor: '#243040',
      textStyle: { color: '#e7edf6', fontSize: 11 },
      axisPointer: { lineStyle: { color: '#2b3a4d' } },
    },
    xAxis: {
      type: 'category',
      boundaryGap: false,
      show: false,
      data: [] as number[],
    },
    yAxis,
    series: legend.map((name) => ({
      name,
      type: 'line',
      showSymbol: false,
      smooth: false,
      lineStyle: { width: 1.6 },
      data: [] as number[],
    })),
  };
}

function init() {
  if (powerElement.value) {
    powerChart = echarts.init(powerElement.value);
    powerChart.setOption(
      shell(
        ['power', 'pack'],
        [
          {
            type: 'value',
            name: 'W',
            nameTextStyle: { ...textStyle, padding: [0, 0, 0, -28] },
            axisLabel,
            splitLine: { lineStyle: { color: '#141d28' } },
          },
          {
            type: 'value',
            name: 'V',
            min: 40,
            max: 56,
            nameTextStyle: { ...textStyle, padding: [0, -26, 0, 0] },
            axisLabel,
            splitLine: { show: false },
          },
        ],
      ),
    );
  }

  if (velocityElement.value) {
    velocityChart = echarts.init(velocityElement.value);
    velocityChart.setOption(
      shell(
        ['cmd vx', 'vx'],
        [
          {
            type: 'value',
            min: -0.4,
            max: 1,
            axisLabel,
            splitLine: { lineStyle: { color: '#141d28' } },
          },
        ],
      ),
    );
  }

  observer = new ResizeObserver(() => {
    powerChart?.resize();
    velocityChart?.resize();
  });
  if (powerElement.value) {
    observer.observe(powerElement.value);
  }
  if (velocityElement.value) {
    observer.observe(velocityElement.value);
  }
}

function draw() {
  const now = performance.now();
  if (now - lastDraw < 120) {
    return;
  }
  lastDraw = now;
  const data = history.value;
  if (!powerChart || !velocityChart) {
    return;
  }

  powerChart.setOption({
    xAxis: { data: data.time },
    series: [{ data: data.power }, { data: data.voltage }],
  });
  velocityChart.setOption({
    xAxis: { data: data.time },
    series: [{ data: data.cmdVx }, { data: data.vx }],
  });
}

onMounted(() => {
  init();
  draw();
});

watch(() => sim.messages, draw);

onBeforeUnmount(() => {
  observer?.disconnect();
  powerChart?.dispose();
  velocityChart?.dispose();
  powerChart = null;
  velocityChart = null;
});
</script>

<template>
  <section class="telemetry panel">
    <div class="panel-title">
      <span>telemetry</span>
      <span class="mono">{{ history.time.length }} samples</span>
    </div>
    <div ref="powerElement" class="chart" />
    <div ref="velocityElement" class="chart" />
  </section>
</template>

<style scoped>
.chart {
  width: 100%;
  height: 116px;
}

.chart + .chart {
  border-top: 1px solid var(--line-soft);
}
</style>
