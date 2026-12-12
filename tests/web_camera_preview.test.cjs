// Offline tests of the RGB-D preview's request and display lifecycle.
const assert = require('node:assert/strict')
const { test } = require('node:test')
const fs = require('node:fs')
const path = require('node:path')
const root = path.resolve(__dirname, '..')
const deps = [path.join(root, 'agri_web')]
const ts = require(require.resolve('typescript', { paths: deps }))
const vue = require(require.resolve('vue', { paths: deps }))
const flush = () => new Promise(setImmediate)

function deferred() {
  let resolve, reject
  const promise = new Promise((yes, no) => { resolve = yes; reject = no })
  return { promise, resolve, reject }
}
function response(withDepth = true, source = 'raw', status = withDepth ? 'ready' : 'unmatched') {
  const parts = withDepth ? ['RGB', 'depth'] : ['RGB']
  const headers = new Headers({ 'X-RGB-Bytes': '3', 'X-RGB-Source': source, 'X-Depth-Status': status })
  if (withDepth) headers.set('X-Depth-Distance-M', '0.823')
  return { ok: true, status: 200, headers,
    blob: async () => new Blob(parts, { type: 'application/octet-stream' }) }
}

function fixture({ waitForDecode = false, waitForLease = false } = {}) {
  const mounted = [], unmounted = [], events = {}, timers = new Map()
  const requests = [], revoked = [], blobs = [], decodes = []
  const starts = [], stopped = []
  let nextTimer = 0
  const doc = { visibilityState: 'visible', addEventListener: (name, fn) => { events[name] = fn },
    removeEventListener: name => { delete events[name] } }
  const devices = vue.ref({ camera: { connected: true } })
  class PreviewURL extends URL {
    static createObjectURL(blob) { blobs.push(blob); return `blob:preview-${blobs.length}` }
    static revokeObjectURL(url) { revoked.push(url) }
  }
  class PreviewImage {
    decode() {
      if (!waitForDecode) return Promise.resolve()
      const pending = deferred()
      decodes.push({ ...pending, src: this.src })
      return pending.promise
    }
  }
  const source = fs.readFileSync(path.join(root, 'agri_web/src/composables/useCameraPreview.ts'), 'utf8')
  const code = ts.transpileModule(source, {
    compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2022 },
  }).outputText
  const modules = {
    vue: { ...vue, onMounted: fn => mounted.push(fn), onBeforeUnmount: fn => unmounted.push(fn),
      onUnmounted: fn => unmounted.push(fn) },
    '../api/robot': {
      cameraRgbdPreviewUrl: (mode, lease) => `/api/camera/rgbd-preview?mode=${mode}${lease ? `&lease=${lease}` : ''}`,
      startCameraYoloPreview: () => {
        const start = deferred()
        starts.push(start)
        if (!waitForLease) start.resolve({ lease: `lease-${starts.length}` })
        return start.promise
      },
      stopCameraYoloPreview: async lease => { stopped.push(lease) },
    },
    './useRealtime': { useRealtime: () => ({ devices, isFresh: value => value !== null && value !== undefined }) },
  }
  const api = new Function('require', 'exports', 'document', 'window', 'URL', 'fetch', 'setTimeout', 'clearTimeout', `${code}; return exports`)(
    name => { assert.ok(Object.hasOwn(modules, name)); return modules[name] }, {}, doc,
    { Image: PreviewImage }, PreviewURL,
    (url, options) => { const pending = deferred(); requests.push({ ...pending, url, options }); return pending.promise },
    (fn, ms) => { timers.set(++nextTimer, { fn, ms }); return nextTimer }, id => timers.delete(id))
  return { state: api.useCameraPreview(), requests, revoked, blobs, decodes, doc, events, devices, timers, starts, stopped,
    mount: () => mounted.forEach(fn => fn()), unmount: () => unmounted.forEach(fn => fn()),
    run: ms => {
      const entry = [...timers].find(([,t]) => t.ms === ms)
      assert.ok(entry, `No ${ms} ms timer`)
      timers.delete(entry[0]); entry[1].fn()
    } }
}

test('preview is opt-in and pauses both images on hide or disconnect', async () => {
  const p = fixture(); p.mount()
  assert.equal(p.requests.length, 0)
  p.state.toggle()
  assert.equal(p.requests.length, 1)
  p.doc.visibilityState = 'hidden'; p.events.visibilitychange()
  assert.equal(p.requests[0].options.signal.aborted, true)
  assert.equal(p.timers.size, 0)
  p.doc.visibilityState = 'visible'; p.events.visibilitychange()
  assert.equal(p.requests.length, 2)
  p.devices.value.camera.connected = false
  assert.equal(p.requests[1].options.signal.aborted, true)
  p.unmount()
})

test('one request delivers and displays both decoded images and the matching distance together', async () => {
  const p = fixture({ waitForDecode: true }); p.mount(); p.state.toggle()
  assert.equal(p.requests[0].url, '/api/camera/rgbd-preview?mode=raw')
  assert.equal(p.requests[0].options.cache, 'no-store')
  p.requests[0].resolve(response()); await flush()
  assert.equal(await p.blobs[0].text(), 'RGB')
  assert.equal(await p.blobs[1].text(), 'depth')
  p.decodes[0].resolve(); await flush()
  assert.equal(p.state.preview.value.rgbUrl, '')
  assert.equal(p.state.preview.value.depthUrl, '')
  p.decodes[1].resolve(); await flush()
  assert.deepEqual(p.state.preview.value, {
    rgbUrl: 'blob:preview-1', rgbSource: 'raw', depthUrl: 'blob:preview-2', depthHeld: false,
    distance: 0.823, status: 'ready', yoloStatus: '',
  })
  p.run(500)
  assert.equal(p.requests.length, 2)
  assert.ok(![...p.timers.values()].some(t => t.ms === 500))
  p.unmount()
  assert.deepEqual(p.revoked, ['blob:preview-1','blob:preview-2'])
})

test('short matching gaps retain the old depth image without its distance, then restore a new pair', async () => {
  const p = fixture(); p.mount(); p.state.toggle()
  p.requests[0].resolve(response()); await flush()
  p.run(500)
  p.requests[1].resolve(response(false)); await flush()
  assert.deepEqual(p.state.preview.value, {
    rgbUrl: 'blob:preview-3', rgbSource: 'raw', depthUrl: 'blob:preview-2', depthHeld: true,
    distance: null, status: 'unmatched', yoloStatus: '',
  })
  assert.deepEqual(p.revoked, ['blob:preview-1'])
  p.run(500)
  p.requests[2].resolve(response()); await flush()
  assert.equal(p.state.preview.value.depthUrl, 'blob:preview-5')
  assert.equal(p.state.preview.value.depthHeld, false)
  assert.equal(p.state.preview.value.distance, 0.823)
  assert.deepEqual(p.revoked, ['blob:preview-1', 'blob:preview-3', 'blob:preview-2'])
  assert.ok(![...p.timers.values()].some(timer => timer.ms === 1500))
  p.unmount()
})

test('repeated matching gaps do not extend the hold or stop the RGB image updating', async () => {
  const p = fixture(); p.mount(); p.state.toggle()
  p.requests[0].resolve(response()); await flush()
  p.run(500)
  p.requests[1].resolve(response(false)); await flush()
  const holdTimer = [...p.timers].find(([, timer]) => timer.ms === 1500)[0]
  p.run(500)
  p.requests[2].resolve(response(false)); await flush()
  assert.ok(p.timers.has(holdTimer))
  assert.equal(p.state.preview.value.depthUrl, 'blob:preview-2')
  assert.equal(p.state.preview.value.rgbUrl, 'blob:preview-4')
  p.run(1500)
  assert.equal(p.state.preview.value.depthUrl, '')
  assert.equal(p.state.preview.value.depthHeld, false)
  assert.equal(p.state.preview.value.rgbUrl, 'blob:preview-4')
  assert.equal(p.state.preview.value.status, 'unmatched')
  p.run(500)
  p.requests[3].resolve(response(false)); await flush()
  assert.equal(p.state.preview.value.depthUrl, '')
  assert.equal(p.revoked.filter(url => url === 'blob:preview-2').length, 1)
  p.unmount()
})

test('unaligned depth and pausing a held preview clear the previous image', async () => {
  const p = fixture(); p.mount(); p.state.toggle()
  p.requests[0].resolve(response()); await flush()
  p.run(500)
  p.requests[1].resolve(response(false, 'raw', 'unaligned')); await flush()
  assert.equal(p.state.preview.value.depthUrl, '')
  p.run(500)
  p.requests[2].resolve(response()); await flush()
  p.run(500)
  p.requests[3].resolve(response(false)); await flush()
  assert.equal(p.state.preview.value.depthHeld, true)
  p.state.toggle()
  assert.equal(p.state.preview.value.depthUrl, '')
  assert.equal(p.state.preview.value.depthHeld, false)
  assert.equal(p.timers.size, 0)
  p.unmount()
})

test('a late response cannot repaint a paused or unmounted pair', async () => {
  const p = fixture(); p.mount(); p.state.toggle()
  const old = p.requests[0]
  p.state.toggle()
  assert.equal(old.options.signal.aborted, true)
  p.state.toggle()
  p.requests[1].resolve(response(false)); await flush()
  old.resolve(response()); await flush()
  assert.equal(p.state.preview.value.depthUrl, '')
  assert.equal(p.state.preview.value.distance, null)
  p.unmount()
  assert.equal(p.state.preview.value.rgbUrl, '')
  assert.equal(p.timers.size, 0)
  assert.equal(p.events.visibilitychange, undefined)
})

test('switching RGB mode clears the old pair and updates the fallback when YOLO frames arrive', async () => {
  const p = fixture(); p.mount(); p.state.toggle()
  const old = p.requests[0]
  p.state.mode.value = 'yolo'
  await flush()
  assert.equal(old.options.signal.aborted, true)
  assert.equal(p.requests[1].url, '/api/camera/rgbd-preview?mode=yolo&lease=lease-1')
  assert.equal(p.state.preview.value.rgbUrl, '')
  assert.equal(p.state.preview.value.depthUrl, '')
  p.requests[1].resolve(response(true, 'yolo-waiting')); await flush()
  old.resolve(response()); await flush()
  assert.equal(p.state.preview.value.rgbSource, 'yolo-waiting')
  assert.ok(p.state.preview.value.depthUrl)
  p.run(500)
  p.requests[2].resolve(response(true, 'yolo')); await flush()
  assert.equal(p.state.preview.value.rgbSource, 'yolo')
  assert.equal(p.state.preview.value.distance, 0.823)
  p.state.mode.value = 'raw'
  assert.deepEqual(p.stopped, ['lease-1'])
  assert.equal(p.requests[3].url, '/api/camera/rgbd-preview?mode=raw')
  assert.equal(p.state.preview.value.depthUrl, '')
  p.unmount()
})

test('selecting YOLO starts a paused preview and abandons a late startup after switching to raw', async () => {
  const p = fixture({ waitForLease: true }); p.mount()
  p.state.mode.value = 'yolo'
  assert.equal(p.state.active.value, true)
  assert.equal(p.starts.length, 1)
  p.state.mode.value = 'raw'
  p.starts[0].resolve({ lease: 'expired-view' }); await flush()
  assert.deepEqual(p.stopped, ['expired-view'])
  assert.equal(p.requests.length, 1)
  assert.match(p.requests[0].url, /mode=raw$/)
  p.unmount()
})

test('a disconnected session recovers and hiding the tab releases its replacement', async () => {
  const p = fixture(); p.mount(); p.state.mode.value = 'yolo'; await flush()
  p.requests[0].resolve({ ok: false, status: 409 }); await flush()
  assert.deepEqual(p.stopped, ['lease-1'])
  p.run(500); await flush()
  assert.match(p.requests[1].url, /lease=lease-2$/)
  p.doc.visibilityState = 'hidden'; p.events.visibilitychange()
  assert.deepEqual(p.stopped, ['lease-1', 'lease-2'])
  assert.equal(p.requests[1].options.signal.aborted, true)
  p.unmount()
})

test('failed and stalled requests clear the pair and back off', async () => {
  const p = fixture(); p.mount(); p.state.toggle()
  p.requests[0].resolve({ ok: false, status: 503 }); await flush()
  assert.match(p.state.error.value, /503/)
  p.run(2000)
  p.requests[1].options.signal.addEventListener('abort', () => p.requests[1].reject(new Error('aborted')))
  p.run(1500); await flush()
  assert.match(p.state.error.value, /超时/)
  assert.equal(p.state.preview.value.distance, null)
  p.unmount()
})
