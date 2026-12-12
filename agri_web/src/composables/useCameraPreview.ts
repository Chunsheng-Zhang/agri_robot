import { computed, onBeforeUnmount, onMounted, readonly, ref, shallowRef, watch } from 'vue'
import { cameraRgbdPreviewUrl, startCameraYoloPreview, stopCameraYoloPreview, type CameraPreviewMode } from '../api/robot'
import { useRealtime } from './useRealtime'

export const cameraPreview = Object.freeze({ rgbWidth: 640, rgbHeight: 480, depthWidth: 320, depthHeight: 240, interval: 500 })
const DEPTH_HOLD_MS = 1500

type Preview = {
  rgbUrl: string
  rgbSource: string
  depthUrl: string
  depthHeld: boolean
  status: string
  yoloStatus: string
  distance: number | null
}

function emptyPreview(status = '', rgbSource = '', yoloStatus = ''): Preview {
  return { rgbUrl: '', rgbSource, depthUrl: '', depthHeld: false, status, yoloStatus, distance: null }
}

function release(preview: Preview, next?: Preview) {
  if (preview.rgbUrl && preview.rgbUrl !== next?.rgbUrl) URL.revokeObjectURL(preview.rgbUrl)
  if (preview.depthUrl && preview.depthUrl !== next?.depthUrl) URL.revokeObjectURL(preview.depthUrl)
}

function decodeImage(url: string) {
  const image = new window.Image()
  image.src = url
  return image.decode()
}

async function readPreview(response: Response): Promise<Preview> {
  const status = response.headers.get('X-Depth-Status') ?? ''
  const rgbSource = response.headers.get('X-RGB-Source') ?? ''
  const yoloStatus = response.headers.get('X-YOLO-Status') ?? ''
  if (response.status === 204) return emptyPreview(status, rgbSource, yoloStatus)
  const bundle = await response.blob()
  const rgbBytes = Number(response.headers.get('X-RGB-Bytes'))
  if (bundle.type.split(';')[0] !== 'application/octet-stream'
      || !Number.isSafeInteger(rgbBytes) || rgbBytes <= 0 || rgbBytes > bundle.size) {
    throw new Error('相机返回的预览数据不完整')
  }
  const preview = emptyPreview(status, rgbSource, yoloStatus)
  try {
    preview.rgbUrl = URL.createObjectURL(bundle.slice(0, rgbBytes, 'image/jpeg'))
    if (bundle.size > rgbBytes) {
      preview.depthUrl = URL.createObjectURL(bundle.slice(rgbBytes, bundle.size, 'image/jpeg'))
      const metres = Number(response.headers.get('X-Depth-Distance-M'))
      if (status === 'ready' && Number.isFinite(metres) && metres > 0) preview.distance = metres
    }
    await Promise.all([
      decodeImage(preview.rgbUrl),
      ...(preview.depthUrl ? [decodeImage(preview.depthUrl)] : []),
    ])
    return preview
  } catch (error) {
    release(preview)
    throw error
  }
}

export function useCameraPreview() {
  const { devices, isFresh } = useRealtime()
  const camera = computed(() => isFresh(devices.value?.camera) ? devices.value?.camera : null)
  const connected = computed(() => camera.value?.connected === true)
  const enabled = ref(false)
  const selected = ref<CameraPreviewMode>('raw')
  const mode = computed({
    get: () => selected.value,
    set: (value: CameraPreviewMode) => {
      selected.value = value
      if (value === 'yolo') enabled.value = true
    },
  })
  const visible = ref(document.visibilityState === 'visible')
  const active = computed(() => enabled.value && visible.value && connected.value)
  const preview = shallowRef<Preview>(emptyPreview())
  const error = ref(''), loading = ref(false)
  let disposed = false, generation = 0
  let controller: AbortController | null = null
  let timer: ReturnType<typeof setTimeout> | undefined
  let depthHoldTimer: ReturnType<typeof setTimeout> | undefined
  let yoloLease: string | null = null

  function show(next = emptyPreview()) {
    const previous = preview.value
    preview.value = next
    release(previous, next)
  }

  function present(next = emptyPreview()) {
    const previous = preview.value
    if (next.status === 'unmatched' && next.rgbUrl && !next.depthUrl && previous.depthUrl) {
      if (!previous.depthHeld) {
        depthHoldTimer = setTimeout(() => {
          depthHoldTimer = undefined
          show({ ...preview.value, depthUrl: '', depthHeld: false })
        }, DEPTH_HOLD_MS)
      }
      show({ ...next, depthUrl: previous.depthUrl, depthHeld: true, distance: null })
      return
    }
    clearTimeout(depthHoldTimer)
    depthHoldTimer = undefined
    show(next)
  }

  function cancel() {
    generation += 1
    clearTimeout(timer)
    timer = undefined
    controller?.abort()
    controller = null
    loading.value = false
    present()
  }

  function stopYolo() {
    if (yoloLease) releaseYolo(yoloLease)
    yoloLease = null
  }

  function releaseYolo(lease: string) {
    // The server expires leases if this request cannot reach it.
    void stopCameraYoloPreview(lease).catch(() => undefined)
  }

  async function update() {
    timer = undefined
    if (disposed || !active.value || controller) return
    const request = new AbortController(), epoch = generation
    const current = () => !disposed && active.value && epoch === generation
    controller = request
    loading.value = true
    let deadline: ReturnType<typeof setTimeout> | undefined
    try {
      if (mode.value === 'yolo' && !yoloLease) {
        const { lease } = await startCameraYoloPreview()
        if (!current()) {
          releaseYolo(lease)
          return
        }
        yoloLease = lease
      }
      const lease = yoloLease
      deadline = setTimeout(() => request.abort(), 1500)
      request.signal.addEventListener('abort', () => clearTimeout(deadline), { once: true })
      const response = await fetch(cameraRgbdPreviewUrl(mode.value, lease), { signal: request.signal, cache: 'no-store' })
      if (response.status === 409 && lease) {
        if (current()) stopYolo()
        return
      }
      if (!response.ok) throw new Error(`画面请求失败（HTTP ${response.status}）`)
      const next = await readPreview(response)
      if (!current() || request.signal.aborted) {
        release(next)
        if (current()) throw new Error('画面请求超时')
        return
      }
      present(next)
      error.value = ''
    } catch (reason) {
      if (current()) {
        present()
        error.value = request.signal.aborted ? '画面请求超时，稍后重试'
          : reason instanceof Error ? reason.message : '画面连接失败，稍后重试'
      }
    } finally {
      clearTimeout(deadline)
      if (controller === request) {
        controller = null
        loading.value = false
      }
      if (current()) timer = setTimeout(() => void update(), error.value ? 2000 : cameraPreview.interval)
    }
  }

  function visibilityChanged() { visible.value = document.visibilityState === 'visible' }
  function toggle() { enabled.value = !enabled.value }
  function imageError() {
    if (!preview.value.rgbUrl) return
    cancel()
    error.value = '画面解码失败，稍后重试'
    if (active.value && !disposed) timer = setTimeout(() => void update(), 2000)
  }

  watch([active, mode], ([isActive]) => {
    cancel()
    stopYolo()
    error.value = ''
    if (isActive && !disposed) void update()
  }, { flush: 'sync' })
  onMounted(() => document.addEventListener('visibilitychange', visibilityChanged))
  onBeforeUnmount(() => {
    disposed = true
    document.removeEventListener('visibilitychange', visibilityChanged)
    cancel()
    stopYolo()
  })
  return { camera, connected, enabled: readonly(enabled), active, mode, preview: readonly(preview),
    error: readonly(error), loading: readonly(loading), toggle, imageError }
}
