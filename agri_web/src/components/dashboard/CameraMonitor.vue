<script setup lang="ts">
import { computed } from 'vue'
import { cameraPreview, useCameraPreview } from '../../composables/useCameraPreview'

const { camera, connected, enabled, active, mode, preview, error, loading, toggle, imageError } = useCameraPreview()

const distanceLabel = computed(() => {
  if (!active.value || error.value) return '—'
  if (preview.value.distance !== null) return `${preview.value.distance.toFixed(2)} m`
  if (preview.value.status === 'no-stable-depth') return '未测到稳定距离'
  if (preview.value.status === 'uncalibrated') return '等待相机内参'
  if (preview.value.status === 'stabilizing') return '正在确认读数'
  return '—'
})

const depthPlaceholder = computed(() => {
  if (!enabled.value) return '画面已暂停'
  if (error.value) return error.value
  if (preview.value.status === 'unavailable') return 'ROS 相机连接不可用'
  if (preview.value.status === 'unaligned') return '等待已对齐到 RGB 的深度图像'
  if (preview.value.status === 'unmatched') return '暂无时间匹配的深度帧'
  return '等待深度图像'
})

const yoloNotice = computed(() => {
  if (!active.value || mode.value !== 'yolo' || preview.value.rgbSource === 'yolo') return ''
  return preview.value.yoloStatus === 'error'
    ? 'YOLO 启动失败，正在重试。'
    : '正在启动 YOLO，标注画面就绪后会自动切换。'
})
</script>

<template>
  <el-card class="camera-panel" shadow="never">
    <template #header>
      <div class="heading">
        <span>相机辅助画面</span>
        <div class="actions">
          <el-tag :type="connected ? 'success' : 'info'">{{ connected ? '相机在线' : '相机未连接 / 状态过期' }}</el-tag>
          <el-button size="small" :disabled="!connected && !enabled" @click="toggle">{{ enabled ? '暂停画面' : '开启画面' }}</el-button>
        </div>
      </div>
    </template>
    <div class="camera-grid">
      <figure>
        <figcaption>
          <span>RGB 彩色图像</span>
          <el-radio-group v-model="mode" size="small" aria-label="RGB 画面来源">
            <el-radio-button value="raw">原图</el-radio-button>
            <el-radio-button value="yolo">YOLO 检测</el-radio-button>
          </el-radio-group>
        </figcaption>
        <div class="video-frame">
          <img v-if="active && preview.rgbUrl" :src="preview.rgbUrl" :alt="preview.rgbSource === 'yolo' ? 'YOLO 标注画面' : 'RGB 相机画面'" @error="imageError" />
          <div v-else class="video-placeholder">{{ !enabled ? '画面已暂停' : !connected ? (camera?.reason || '等待相机图像') : error || (loading ? '正在获取画面…' : '等待画面更新') }}</div>
        </div>
        <p v-if="yoloNotice && !error" class="distance-note" role="status">{{ yoloNotice }}</p>
      </figure>
      <figure>
        <figcaption><span>深度图像 · Turbo<span v-if="active && preview.depthUrl && !preview.depthHeld"> · 已配对</span></span></figcaption>
        <div class="video-frame">
          <img v-if="active && preview.depthUrl" :src="preview.depthUrl" :alt="preview.depthHeld ? '上一帧 Turbo 深度画面' : 'Turbo 伪彩色深度画面，圆圈标出测距区域'" @error="imageError" />
          <div v-else class="video-placeholder">{{ depthPlaceholder }}</div>
          <span v-if="active && preview.depthHeld" class="depth-held" role="status">上一帧 · 等待深度配对</span>
        </div>
        <div v-if="active && preview.depthUrl" class="depth-legend">
          <span>≤ 0.5 m</span><span class="turbo-scale" aria-hidden="true"></span><span>≥ 2.0 m</span>
          <span class="invalid-depth"><i aria-hidden="true"></i> 无读数</span>
        </div>
        <div class="depth-reading">
          <span>最近稳定距离</span><strong :class="{ measured: preview.distance !== null }">{{ distanceLabel }}</strong>
        </div>
        <p v-if="active && preview.distance !== null" class="distance-note">圆圈标出最近的稳定表面，数值为到相机的直线距离。</p>
      </figure>
    </div>
    <div class="camera-meta">RGB {{ cameraPreview.rgbWidth }} × {{ cameraPreview.rgbHeight }} · 深度 {{ cameraPreview.depthWidth }} × {{ cameraPreview.depthHeight }} · 最多刷新 2 次/秒 · 切到后台自动暂停</div>
  </el-card>
</template>

<style scoped>
.camera-panel { border: 1px solid #e8eee9; border-radius: 10px; margin: 20px 0; }
.heading, .actions { display: flex; justify-content: space-between; align-items: center; flex-wrap: wrap; gap: 10px; }
.camera-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(min(100%, 270px), 1fr)); gap: 20px; }
figure { min-width: 0; margin: 0; }
figcaption { display: flex; align-items: center; justify-content: space-between; flex-wrap: wrap; gap: 8px; min-height: 26px; margin-bottom: 8px; font-size: 13px; font-weight: 600; color: #35473e; }
.video-frame { position: relative; aspect-ratio: 4 / 3; max-height: 360px; min-height: 140px; background: #14251d; border-radius: 8px; display: grid; place-items: center; overflow: hidden; }
.video-frame img { display: block; width: 100%; height: 100%; max-height: 360px; object-fit: contain; }
.video-placeholder { color: #c0cdc5; padding: 16px 12px; text-align: center; }
.depth-held { position: absolute; bottom: 10px; inset-inline-start: 10px; padding: 5px 8px; border-radius: 4px; color: #fff4d9; background: #19241f; font-size: 12px; font-weight: 600; }
.depth-legend { display: flex; gap: 8px; align-items: center; max-width: 420px; margin: 10px 0 0; color: #58695f; font-size: 12px; white-space: nowrap; }
.turbo-scale { flex: 1; height: 7px; border-radius: 4px; background: linear-gradient(to right, #30123b, #4559cb, #3e9bfe, #19d5cd, #46f884, #a1fd3d, #e1dd37, #fea732, #f05b12, #c52603, #7a0403); }
.invalid-depth { display: inline-flex; gap: 5px; align-items: center; }
.invalid-depth i { width: 8px; height: 8px; border-radius: 2px; background: #000; }
.depth-reading { display: flex; flex-wrap: wrap; align-items: baseline; gap: 8px 14px; margin-top: 10px; padding: 10px 12px; background: #edf4ef; border-radius: 6px; font-size: 13px; color: #41604d; }
.depth-reading strong { color: #173c2a; font-variant-numeric: tabular-nums; }
.depth-reading strong.measured { font-size: 20px; }
.distance-note { margin: 6px 0 0; font-size: 12px; color: #58695f; }
.camera-meta { padding-top: 12px; color: #7b8980; font-size: 12px; line-height: 1.6; }
</style>
