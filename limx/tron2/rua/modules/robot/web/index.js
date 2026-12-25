import { startVideo } from "./video.js"

function escapeHtml(value) {
  const el = document.createElement("span")
  el.textContent = String(value)
  return el.innerHTML
}

  const CAMERAS = [
    { key: "left_wrist", title: "左腕相机", code: "LEFT_WRIST" },
    { key: "head", title: "头部相机", code: "HEAD" },
    { key: "right_wrist", title: "右腕相机", code: "RIGHT_WRIST" },
  ];

  const JOINT_LABELS = [
    "J1 肩俯仰",
    "J2 肩滚转",
    "J3 肩偏航",
    "J4 肘关节",
    "J5 腕偏航",
    "J6 腕俯仰",
    "J7 腕滚转",
  ];

  function fmt(num, digits = 2) {
    if (num === null || num === undefined || Number.isNaN(Number(num))) return "—";
    return Number(num).toFixed(digits);
  }

export async function mount(root,signal) {
    const css=document.createElement("link")
    css.rel="stylesheet"
    css.href=new URL("./style.css", import.meta.url)
    const styled=new Promise((resolve,reject)=>{css.onload=resolve;css.onerror=reject})
    root.append(css)
    await styled
    if(signal.aborted) return
    const body=document.createElement("div")
    root.append(body)
    const apiRequest=async (url,{timeoutMs=120000,...options}={})=>{
      const response=await fetch(url,{...options,headers:{"Content-Type":"application/json"},
        signal:AbortSignal.any([signal,AbortSignal.timeout(timeoutMs)])})
      const data=await response.json()
      if(!response.ok) throw Error(data.detail?.message||data.detail||"请求失败")
      return data
    }
    function toast(msg,kind,delay=3500){
      const el=document.createElement("div")
      el.className="toast "+kind
      el.textContent=msg
      $(".toast-container").append(el)
      setTimeout(()=>el.remove(),delay)
    }
    function setGlobalConnection(status,label){
      $("#link").textContent=label
      if(status==="offline") { latestState=null; $("#manual").checked=false; updateMotionButtonsState() }
    }

    let alive = true;
    let pollTimer = null;
    let historyTimer = null;
    let latestState = null;
    let defaults = null;
    let streamsPaused = false;
    let cameraFps = window.localStorage.getItem("rua_cam_fps_v2") || "5";
    if (!["1", "2", "5", "10", "native"].includes(cameraFps)) cameraFps = "5";
    let cameraScale = window.localStorage.getItem("rua_cam_scale") || "full";
    if (!["full", "half"].includes(cameraScale)) cameraScale = "full";
    let activeSubtab = "eef";
    let eefArm = "left";
    let eefFrame = "base";
    let eefPosStepMm = 20;
    let eefRotStepDeg = 10;
    let absOriMode = "euler";
    let jointsArmMode = "left";
    let jointNudgeStep = 5;
    let gripperSide = "left";
    let jointsEditorSeeded = false;
    let headEditorSeeded = false;
    let busyInFlight = false;
    let stateFetching = false;
    let historyFetching = false;

    body.innerHTML = `
      <div class="toast-container" role="status"></div>
      <div class="top"><h1>机器人操控</h1><span id="link">连接中</span>
      <label title="首次操作前请解锁"><input id="manual" type="checkbox" disabled> 启用手动控制</label></div>
      <p id="notice">请确认现场安全且无其他控制端发令。软件取消不能替代硬件急停。</p>
      <section class="card status-strip">
        <div class="status-metrics">
          <div class="metric"><span class="metric-label">设备序列号</span><span class="metric-value" id="m-serial">—</span></div>
          <div class="metric"><span class="metric-label">运行模式</span><span class="metric-value" id="m-mode">—</span></div>
          <div class="metric"><span class="metric-label">电机 / 碰撞</span><span class="metric-value" id="m-motor">—</span></div>
          <div class="metric"><span class="metric-label">电池电量</span><span class="metric-value" id="m-battery">—</span></div>
          <div class="metric"><span class="metric-label">通信延迟</span><span class="metric-value" id="m-rtt">—</span></div>
          <div class="metric"><span class="metric-label">动作状态</span><span class="metric-value" id="m-motion">读取中</span></div>
        </div>
        <div class="status-actions">
          <button type="button" class="btn btn-sm" id="btn-refresh-state">↻ 刷新状态</button>
          <button type="button" class="btn btn-sm btn-soft" id="btn-reset-all" title="依次复位：头部(-50°,0°) → 双臂默认关节 → 双夹爪闭合(0mm)">⌂ 全部回默认</button>
          <button type="button" class="btn btn-sm btn-danger" id="btn-cancel-motion" disabled>■ 取消运动</button>
        </div>
      </section>

      <section class="card cameras-panel">
        <div class="card-header">
          <div>
            <h2>三路相机</h2>
            <p>点击画面放大 · 深度为原始视角，未与彩色图对齐 · 深色空洞表示缺测</p>
          </div>
          <div class="status-actions camera-controls-bar">
            <div class="segmented" id="mode">
              <button data-val="pair" class="active">RGB + 深度</button>
              <button data-val="rgb">RGB</button><button data-val="depth">深度</button>
            </div><button class="btn btn-sm" id="info">相机参数</button>
            <div class="cam-ctrl-group">
              <span class="cam-ctrl-label">帧率</span>
              <div class="segmented" id="cam-fps-seg">
                <button type="button" class="${cameraFps === "1" ? "active" : ""}" data-val="1">1 FPS</button>
                <button type="button" class="${cameraFps === "2" ? "active" : ""}" data-val="2">2 FPS</button>
                <button type="button" class="${cameraFps === "5" ? "active" : ""}" data-val="5">5 FPS</button>
                <button type="button" class="${cameraFps === "10" ? "active" : ""}" data-val="10">10 FPS</button>
                <button type="button" class="${cameraFps === "native" ? "active" : ""}" data-val="native">原生</button>
              </div>
            </div>
            <div class="cam-ctrl-group">
              <span class="cam-ctrl-label">分辨率</span>
              <div class="segmented" id="cam-scale-seg">
                <button type="button" class="${cameraScale === "full" ? "active" : ""}" data-val="full">全分辨率</button>
                <button type="button" class="${cameraScale === "half" ? "active" : ""}" data-val="half">半分辨率 1/2</button>
              </div>
            </div>
            <button type="button" class="btn btn-sm" id="btn-toggle-streams">暂停实时流</button>
            <button type="button" class="btn btn-sm" id="btn-reload-streams">重连画面</button>
          </div>
        </div>
        <div id="ruler"><span>深度色标</span> 0 <span class="legend"></span><select id="range"><option value="500">500 mm</option><option value="1000">1000 mm</option><option value="1500" selected>1500 mm</option><option value="3000">3000 mm</option></select><span>在深度图上指向或点击测距</span></div>
        <dialog id="zoom"><div class="top"><strong></strong><button class="btn btn-sm">关闭</button></div><div id="big"></div><pre></pre></dialog>
        <div class="camera-grid">
          ${CAMERAS.map(
            (c) => `
            <div class="camera-card" data-cam="${c.key}">
              <div class="camera-viewport" data-zoom-cam="${c.key}">
                <img id="cam-img-${c.key}" alt="${c.title}">
                <div class="camera-placeholder" id="cam-ph-${c.key}">
                  <strong>${c.title}</strong>
                  <span>连接视频流中...</span>
                </div>
              </div>
              <canvas width="640" height="480" id="dep-${c.key}" aria-label="${c.title}深度图"></canvas>
              <div class="depth-label" id="read-${c.key}">连接深度流…</div>
              <div class="camera-bar">
                <div class="camera-bar-left">
                  <strong>${c.title}</strong>
                </div>
                <div class="camera-bar-left">
                  <span class="camera-meta" id="cam-meta-${c.key}">—</span>
                  <button type="button" class="btn-cam" data-snap-cam="${c.key}">RGB</button><a class="btn-cam" href="/api/robot/rgbd/${c.key}/capture.zip" download title="保存当前最新配对的 RGB、16 位深度与参数">RGBD ↓</a>
                </div>
              </div>
            </div>
          `
          ).join("")}
        </div>
      </section>

      <div class="main-grid">
        <!-- Left column: Live Telemetry & Action History -->
        <div class="stack">
          <section class="card">
            <div class="card-header">
              <div>
                <h2>末端位姿 · 头部 · 夹爪实时遥测</h2>
                <p>参考系 base_Link（+X 前 / +Y 左 / +Z 上）· 原生 MoveP TCP</p>
              </div>
            </div>
            <div class="card-body">
              <div class="pose-dual-grid">
                ${["left", "right"]
                  .map(
                    (side) => `
                  <div class="arm-box">
                    <div class="arm-box-head">
                      <strong>${side === "left" ? "左臂 TCP" : "右臂 TCP"}</strong>
                      <span>MoveP_${side}_TCP</span>
                    </div>
                    <div class="xyz-row">
                      <div class="xyz-cell"><span class="ax-x">X (mm)</span><strong id="t-${side}-x">—</strong></div>
                      <div class="xyz-cell"><span class="ax-y">Y (mm)</span><strong id="t-${side}-y">—</strong></div>
                      <div class="xyz-cell"><span class="ax-z">Z (mm)</span><strong id="t-${side}-z">—</strong></div>
                    </div>
                    <div class="kv-line"><span>RPY (deg)</span><code id="t-${side}-rpy">—</code></div>
                    <div class="kv-line"><span>Quat xyzw</span><code id="t-${side}-quat">—</code></div>
                  </div>
                `
                  )
                  .join("")}
              </div>

              <div class="sub-telemetry-grid">
                <div class="arm-box">
                  <div class="arm-box-head">
                    <strong>头部主动云台</strong>
                    <span>默认 -50° / 0°</span>
                  </div>
                  <div class="kv-line"><span>俯仰 Pitch (+抬头/-低头)</span><code id="t-head-pitch">—</code></div>
                  <div class="kv-line"><span>偏航 Yaw (+左转/-右转)</span><code id="t-head-yaw">—</code></div>
                </div>
                <div class="arm-box">
                  <div class="arm-box-head">
                    <strong>双臂夹爪开度</strong>
                    <span>0 ~ 85 mm (默认闭合)</span>
                  </div>
                  <div class="gripper-bar-row">
                    <div class="gripper-bar-head"><span>左夹爪</span><code id="t-grip-left">—</code></div>
                    <div class="bar-track"><div class="bar-fill" id="t-grip-left-bar"></div></div>
                  </div>
                  <div class="gripper-bar-row">
                    <div class="gripper-bar-head"><span>右夹爪</span><code id="t-grip-right">—</code></div>
                    <div class="bar-track"><div class="bar-fill" id="t-grip-right-bar"></div></div>
                  </div>
                </div>
              </div>
            </div>
          </section>

          <section class="card">
            <div class="card-header">
              <div>
                <h2>双臂 14 关节实时角度</h2>
                <p>单位：度 (°) · 进度条显示当前角度在限位区间内的相对位置</p>
              </div>
            </div>
            <div class="card-body">
              <div class="joint-telemetry-grid">
                <div>
                  <div class="section-row"><span class="section-title">左臂 (L)</span></div>
                  <div class="joint-list" id="t-joints-left"></div>
                </div>
                <div>
                  <div class="section-row"><span class="section-title">右臂 (R)</span></div>
                  <div class="joint-list" id="t-joints-right"></div>
                </div>
              </div>
            </div>
          </section>

          <section class="card">
            <div class="card-header">
              <div>
                <h2>近期控制记录</h2>
                <p>记录每次执行的动作参数、耗时与实测状态</p>
              </div>
              <button type="button" class="btn btn-xs" id="btn-refresh-history">刷新</button>
            </div>
            <div class="card-body">
              <div class="history-list" id="action-history">
                <div class="empty-hint">暂无执行记录</div>
              </div>
            </div>
          </section>
        </div>

        <!-- Right column: Control Panel -->
        <section class="card">
          <div class="subtabs" id="control-subtabs" role="tablist">
            <button type="button" class="subtab active" data-subtab="eef">末端位姿 (MoveP)</button>
            <button type="button" class="subtab" data-subtab="joints">关节角度 (MoveJ)</button>
            <button type="button" class="subtab" data-subtab="gripper">夹爪 (MoveG)</button>
            <button type="button" class="subtab" data-subtab="head">头部云台 (MoveH)</button>
          </div>
          <div class="card-body">
            <!-- Subtab 1: EEF -->
            <div id="pane-eef">
              <div class="control-section">
                <div class="section-row">
                  <div class="segmented" id="eef-arm-seg">
                    <button type="button" class="active" data-val="left">左臂 (L)</button>
                    <button type="button" data-val="right">右臂 (R)</button>
                  </div>
                  <div class="segmented" id="eef-frame-seg">
                    <button type="button" class="active" data-val="base">基座系 base</button>
                    <button type="button" data-val="tool">工具系 tool</button>
                  </div>
                </div>
                <div class="section-row">
                  <span class="section-title">平移快捷点动</span>
                  <div class="segmented" id="eef-step-seg">
                    <button type="button" data-val="5">5mm</button>
                    <button type="button" data-val="10">10mm</button>
                    <button type="button" class="active" data-val="20">20mm</button>
                    <button type="button" data-val="50">50mm</button>
                  </div>
                </div>
                <div class="jog-grid">
                  <div class="jog-pair">
                    <button type="button" class="jog-btn ax-x motion-btn" data-jog="dx" data-dir="1">+X 前</button>
                    <button type="button" class="jog-btn ax-x motion-btn" data-jog="dx" data-dir="-1">-X 后</button>
                  </div>
                  <div class="jog-pair">
                    <button type="button" class="jog-btn ax-y motion-btn" data-jog="dy" data-dir="1">+Y 左</button>
                    <button type="button" class="jog-btn ax-y motion-btn" data-jog="dy" data-dir="-1">-Y 右</button>
                  </div>
                  <div class="jog-pair">
                    <button type="button" class="jog-btn ax-z motion-btn" data-jog="dz" data-dir="1">+Z 上</button>
                    <button type="button" class="jog-btn ax-z motion-btn" data-jog="dz" data-dir="-1">-Z 下</button>
                  </div>
                </div>

                <div class="section-row">
                  <span class="section-title">姿态快捷点动</span>
                  <div class="segmented" id="eef-rot-seg">
                    <button type="button" data-val="5">5°</button>
                    <button type="button" class="active" data-val="10">10°</button>
                    <button type="button" data-val="20">20°</button>
                  </div>
                </div>
                <div class="jog-grid">
                  <div class="jog-pair">
                    <button type="button" class="jog-btn ax-x motion-btn" data-jog="rx" data-dir="1">+Rx</button>
                    <button type="button" class="jog-btn ax-x motion-btn" data-jog="rx" data-dir="-1">-Rx</button>
                  </div>
                  <div class="jog-pair">
                    <button type="button" class="jog-btn ax-y motion-btn" data-jog="ry" data-dir="1">+Ry</button>
                    <button type="button" class="jog-btn ax-y motion-btn" data-jog="ry" data-dir="-1">-Ry</button>
                  </div>
                  <div class="jog-pair">
                    <button type="button" class="jog-btn ax-z motion-btn" data-jog="rz" data-dir="1">+Rz</button>
                    <button type="button" class="jog-btn ax-z motion-btn" data-jog="rz" data-dir="-1">-Rz</button>
                  </div>
                </div>
              </div>

              <div class="control-section">
                <div class="section-row">
                  <span class="section-title">自定义相对增量</span>
                  <button type="button" class="btn btn-xs btn-ghost" id="btn-zero-delta">清零</button>
                </div>
                <div class="form-grid-3">
                  <div class="field"><label>dX (mm)</label><input id="in-dx" type="number" step="5" value="0"></div>
                  <div class="field"><label>dY (mm)</label><input id="in-dy" type="number" step="5" value="0"></div>
                  <div class="field"><label>dZ (mm)</label><input id="in-dz" type="number" step="5" value="0"></div>
                </div>
                <div class="form-grid-3">
                  <div class="field"><label>Rx (°)</label><input id="in-rx" type="number" step="5" value="0"></div>
                  <div class="field"><label>Ry (°)</label><input id="in-ry" type="number" step="5" value="0"></div>
                  <div class="field"><label>Rz (°)</label><input id="in-rz" type="number" step="5" value="0"></div>
                </div>
                <button type="button" class="btn btn-primary btn-block motion-btn" id="btn-exec-delta">执行末端相对增量</button>
              </div>

              <div class="control-section">
                <div class="section-row">
                  <span class="section-title">末端绝对位姿 (base_Link)</span>
                  <div class="inline">
                    <div class="segmented" id="abs-ori-seg">
                      <button type="button" class="active" data-val="euler">欧拉角 RPY</button>
                      <button type="button" data-val="quat">四元数 xyzw</button>
                    </div>
                    <button type="button" class="btn btn-xs" id="btn-fill-abs-pose">读取当前位姿</button>
                  </div>
                </div>
                <p class="helper-text">坐标单位为米 (m)；姿态留空表示保持当前末端朝向</p>
                <div class="form-grid-3">
                  <div class="field"><label>X (m)</label><input id="abs-x" type="number" step="0.01" placeholder="0.450"></div>
                  <div class="field"><label>Y (m)</label><input id="abs-y" type="number" step="0.01" placeholder="0.250"></div>
                  <div class="field"><label>Z (m)</label><input id="abs-z" type="number" step="0.01" placeholder="-0.300"></div>
                </div>
                <div id="abs-euler-fields" class="form-grid-3">
                  <div class="field"><label>Roll (°)</label><input id="abs-roll" type="number" step="1" placeholder="0"></div>
                  <div class="field"><label>Pitch (°)</label><input id="abs-pitch" type="number" step="1" placeholder="0"></div>
                  <div class="field"><label>Yaw (°)</label><input id="abs-yaw" type="number" step="1" placeholder="0"></div>
                </div>
                <div id="abs-quat-fields" class="form-grid-4" hidden>
                  <div class="field"><label>qx</label><input id="abs-qx" type="number" step="0.01" placeholder="0"></div>
                  <div class="field"><label>qy</label><input id="abs-qy" type="number" step="0.01" placeholder="0"></div>
                  <div class="field"><label>qz</label><input id="abs-qz" type="number" step="0.01" placeholder="0"></div>
                  <div class="field"><label>qw</label><input id="abs-qw" type="number" step="0.01" placeholder="1"></div>
                </div>
                <button type="button" class="btn btn-block motion-btn" id="btn-exec-abs-pose">执行末端绝对位姿</button>
              </div>
            </div>

            <!-- Subtab 2: Joints -->
            <div id="pane-joints" hidden>
              <div class="control-section">
                <div class="section-row">
                  <span class="section-title">默认关节位置</span>
                </div>
                <p class="helper-text">
                  左臂默认：<code>[-40, +60, -60, -60, +30, -30, -30]°</code><br>
                  右臂默认：<code>[-40, -60, +60, -60, -30, -30, +30]°</code>
                </p>
                <div class="preset-row">
                  <button type="button" class="btn btn-soft motion-btn" data-default-arm="both">双臂回默认</button>
                  <button type="button" class="btn motion-btn" data-default-arm="left">左臂回默认</button>
                  <button type="button" class="btn motion-btn" data-default-arm="right">右臂回默认</button>
                </div>
              </div>

              <div class="control-section">
                <div class="section-row">
                  <div class="segmented" id="joints-arm-seg">
                    <button type="button" class="active" data-val="left">左臂 (7轴)</button>
                    <button type="button" data-val="right">右臂 (7轴)</button>
                    <button type="button" data-val="both">双臂 (14轴)</button>
                  </div>
                  <div class="inline">
                    <div class="segmented" id="joints-step-seg">
                      <button type="button" data-val="1">1°</button>
                      <button type="button" class="active" data-val="5">5°</button>
                      <button type="button" data-val="10">10°</button>
                    </div>
                    <button type="button" class="btn btn-xs" id="btn-fill-joints">读取当前值</button>
                  </div>
                </div>

                <div class="joint-editor-list" id="joints-editor-list"></div>

                <div class="form-grid-2">
                  <div class="field">
                    <label>运动时间 (秒，留空自动计算)</label>
                    <input id="joints-duration" type="number" min="0.5" max="60" step="0.5" placeholder="自动">
                  </div>
                  <button type="button" class="btn btn-primary motion-btn" id="btn-exec-joints">执行关节目标</button>
                </div>
              </div>
            </div>

            <!-- Subtab 3: Gripper -->
            <div id="pane-gripper" hidden>
              <div class="control-section">
                <div class="section-row">
                  <span class="section-title">选择夹爪</span>
                  <div class="segmented" id="gripper-side-seg">
                    <button type="button" class="active" data-val="left">左夹爪</button>
                    <button type="button" data-val="right">右夹爪</button>
                    <button type="button" data-val="both">双夹爪</button>
                  </div>
                </div>
                <div class="preset-row">
                  <button type="button" class="btn btn-soft motion-btn" id="btn-grip-default">完全闭合 (默认 0mm)</button>
                  <button type="button" class="btn motion-btn" data-grip-preset="42.5">半开 (42.5mm)</button>
                  <button type="button" class="btn motion-btn" data-grip-preset="85">全开 (85mm)</button>
                </div>
              </div>

              <div class="control-section">
                <div class="slider-card">
                  <div class="slider-head">
                    <label for="grip-opening-num">目标开口宽度 (mm)</label>
                    <div class="slider-input-wrap">
                      <input id="grip-opening-num" type="number" min="0" max="85" step="1" value="0">
                      <span>mm</span>
                    </div>
                  </div>
                  <input id="grip-opening-range" type="range" min="0" max="85" step="0.5" value="0">
                  <div class="slider-limits"><span>0 mm (闭合)</span><span>42.5 mm</span><span>85 mm (最大)</span></div>
                </div>

                <div class="form-grid-2">
                  <div class="field">
                    <label>速度档位 (1 ~ 100)</label>
                    <input id="grip-speed" type="number" min="1" max="100" step="5" value="30">
                  </div>
                  <div class="field">
                    <label>力度档位 (0 ~ 100)</label>
                    <input id="grip-force" type="number" min="0" max="100" step="5" value="30">
                  </div>
                </div>

                <button type="button" class="btn btn-primary btn-block motion-btn" id="btn-exec-gripper">执行夹爪控制</button>
              </div>
            </div>

            <!-- Subtab 4: Head -->
            <div id="pane-head" hidden>
              <div class="control-section">
                <div class="section-row">
                  <span class="section-title">快捷视角</span>
                </div>
                <div class="preset-row">
                  <button type="button" class="btn btn-soft motion-btn" id="btn-head-default">回默认位置 (俯仰 -50°, 偏航 0°)</button>
                  <button type="button" class="btn motion-btn" id="btn-head-level">平视前方 (0°, 0°)</button>
                </div>
                <div class="form-grid-2">
                  <div class="jog-pair">
                    <button type="button" class="jog-btn motion-btn" data-head-nudge="pitch" data-delta="10">▲ 抬头 +10°</button>
                    <button type="button" class="jog-btn motion-btn" data-head-nudge="pitch" data-delta="-10">▼ 低头 -10°</button>
                  </div>
                  <div class="jog-pair">
                    <button type="button" class="jog-btn motion-btn" data-head-nudge="yaw" data-delta="15">◀ 左转 +15°</button>
                    <button type="button" class="jog-btn motion-btn" data-head-nudge="yaw" data-delta="-15">▶ 右转 -15°</button>
                  </div>
                </div>
              </div>

              <div class="control-section">
                <div class="section-row">
                  <span class="section-title">自定义云台角度</span>
                  <button type="button" class="btn btn-xs" id="btn-fill-head">读取当前角度</button>
                </div>

                <div class="slider-card">
                  <div class="slider-head">
                    <label for="head-pitch-num">俯仰 Pitch (+抬头 / -低头)</label>
                    <div class="slider-input-wrap">
                      <input id="head-pitch-num" type="number" min="-60" max="45" step="1" value="-50">
                      <span>°</span>
                    </div>
                  </div>
                  <input id="head-pitch-range" type="range" min="-60" max="45" step="1" value="-50">
                  <div class="slider-limits"><span>-60° (低头极限)</span><span>默认 -50°</span><span>+45° (抬头极限)</span></div>
                </div>

                <div class="slider-card">
                  <div class="slider-head">
                    <label for="head-yaw-num">偏航 Yaw (+机器人左转 / -右转)</label>
                    <div class="slider-input-wrap">
                      <input id="head-yaw-num" type="number" min="-88" max="88" step="1" value="0">
                      <span>°</span>
                    </div>
                  </div>
                  <input id="head-yaw-range" type="range" min="-88" max="88" step="1" value="0">
                  <div class="slider-limits"><span>-88° (右转)</span><span>0° (正中)</span><span>+88° (左转)</span></div>
                </div>

                <div class="form-grid-2">
                  <div class="field">
                    <label>运动时间 (秒，留空自动)</label>
                    <input id="head-duration" type="number" min="0.5" max="60" step="0.5" placeholder="自动">
                  </div>
                  <button type="button" class="btn btn-primary motion-btn" id="btn-exec-head">执行头部转动</button>
                </div>
              </div>
            </div>
          </div>
        </section>
      </div>
    `;

    // ── Helpers for UI state & controls ──────────────────────────────────────

    const $ = (sel) => root.querySelector(sel);
    const $$ = (sel) => Array.from(root.querySelectorAll(sel));

    function updateMotionButtonsState() {
      const connected = Boolean(latestState && latestState.connected);
      const ready = Boolean(latestState && latestState.motion_readiness && latestState.motion_readiness.ready);
      const robotBusy = Boolean(latestState && latestState.motion && latestState.motion.busy);
      $("#manual").disabled = !connected || !ready;
      if ($("#manual").disabled) $("#manual").checked = false;
      const disabled = !$("#manual").checked || !connected || !ready || robotBusy || busyInFlight;
      $$(".motion-btn").forEach((btn) => {
        btn.disabled = disabled;
      });
      const resetAll = $("#btn-reset-all");
      if (resetAll) resetAll.disabled = disabled;
      const cancelBtn = $("#btn-cancel-motion");
      if (cancelBtn) cancelBtn.disabled = !(robotBusy || busyInFlight);
    }

    async function runCommand(label, url, body) {
      if (!$("#manual").checked || !latestState?.motion_readiness?.ready) return;
      if (url.endsWith("reset-all") && !confirm("将依次复位云台、双臂并闭合双爪。确认工作区已清空？")) return;
      if (busyInFlight) {
        toast("已有指令正在执行，请稍候", "warn");
        return null;
      }
      busyInFlight = true;
      updateMotionButtonsState();
      try {
        const res = await apiRequest(url, {
          method: "POST",
          body: JSON.stringify(body || {}),
        });
        const status = res.status || "completed";
        const kind = status === "completed" || status === "accepted" ? "ok" : status === "error" ? "err" : "warn";
        toast(res.message || `${label}完成`, kind);
        await fetchState(false);
        await fetchHistory();
        return res;
      } catch (err) {
        toast(`${label}失败：${err.message}`, "err", 5500);
        await fetchState(false);
        await fetchHistory();
        return null;
      } finally {
        busyInFlight = false;
        updateMotionButtonsState();
      }
    }

    const video = startVideo(root, signal, CAMERAS, toast);
    const startCameraStreams = () => video.configure(cameraFps, cameraScale, streamsPaused);
    $("#manual").onchange = updateMotionButtonsState;
    document.addEventListener("visibilitychange", () => {
      if (document.hidden) { $("#manual").checked = false; updateMotionButtonsState(); }
    }, { signal });
    updateMotionButtonsState();

    // ── Joint Editor Rendering ───────────────────────────────────────────────

    function renderJointEditors() {
      const container = $("#joints-editor-list");
      if (!container) return;
      const lower = (defaults && defaults.joints && defaults.joints.lower_deg) || [];
      const upper = (defaults && defaults.joints && defaults.joints.upper_deg) || [];
      const indices =
        jointsArmMode === "left"
          ? [0, 1, 2, 3, 4, 5, 6]
          : jointsArmMode === "right"
          ? [7, 8, 9, 10, 11, 12, 13]
          : [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13];

      const curLeft = (latestState && latestState.joints && latestState.joints.left_deg) || [];
      const curRight = (latestState && latestState.joints && latestState.joints.right_deg) || [];
      const curAll = [...curLeft, ...curRight];

      container.innerHTML = indices
        .map((idx) => {
          const isLeft = idx < 7;
          const localIdx = isLeft ? idx : idx - 7;
          const armPrefix = isLeft ? "L" : "R";
          const lo = lower[idx] !== undefined ? lower[idx] : -180;
          const hi = upper[idx] !== undefined ? upper[idx] : 180;
          const curVal = curAll[idx] !== undefined ? Number(curAll[idx]).toFixed(1) : "0.0";
          return `
            <div class="joint-editor-row" data-jidx="${idx}">
              <div class="joint-editor-name">
                <strong>${armPrefix}-${JOINT_LABELS[localIdx]}</strong>
                <small>[${lo.toFixed(0)}°, ${hi.toFixed(0)}°]</small>
              </div>
              <span class="joint-editor-cur" id="je-cur-${idx}">${curAll[idx] !== undefined ? curVal + "°" : "—"}</span>
              <input type="range" id="je-range-${idx}" min="${lo}" max="${hi}" step="0.5" value="${curVal}">
              <input type="number" id="je-num-${idx}" min="${lo}" max="${hi}" step="0.5" value="${curVal}">
              <div class="nudge-group">
                <button type="button" class="btn btn-xs motion-btn" data-nudge-arm="${isLeft ? "left" : "right"}" data-nudge-j="${localIdx + 1}" data-nudge-dir="-1">−</button>
                <button type="button" class="btn btn-xs motion-btn" data-nudge-arm="${isLeft ? "left" : "right"}" data-nudge-j="${localIdx + 1}" data-nudge-dir="1">+</button>
              </div>
            </div>
          `;
        })
        .join("");

      for (const idx of indices) {
        const rangeEl = $(`#je-range-${idx}`);
        const numEl = $(`#je-num-${idx}`);
        if (rangeEl && numEl) {
          rangeEl.addEventListener("input", () => {
            numEl.value = rangeEl.value;
          });
          numEl.addEventListener("input", () => {
            rangeEl.value = numEl.value;
          });
        }
      }

      container.querySelectorAll("[data-nudge-j]").forEach((btn) => {
        btn.addEventListener("click", () => {
          const arm = btn.dataset.nudgeArm;
          const jointIndex = Number(btn.dataset.nudgeJ);
          const dir = Number(btn.dataset.nudgeDir);
          runCommand(`微调${arm === "left" ? "左" : "右"}臂 J${jointIndex}`, "/api/robot/joints/nudge", {
            arm,
            joint_index: jointIndex,
            delta_deg: dir * jointNudgeStep,
          });
        });
      });

      updateMotionButtonsState();
    }

    function fillJointInputsFromLive() {
      if (!latestState || !latestState.joints) return;
      const all = [...latestState.joints.left_deg, ...latestState.joints.right_deg];
      for (let i = 0; i < 14; i++) {
        const val = Number(all[i]).toFixed(2);
        const r = $(`#je-range-${i}`);
        const n = $(`#je-num-${i}`);
        if (r) r.value = val;
        if (n) n.value = val;
      }
      jointsEditorSeeded = true;
    }

    function fillAbsPoseFromLive() {
      const eef = latestState && latestState.eef && latestState.eef[eefArm];
      if (!eef) {
        toast("暂无实时末端位姿", "warn");
        return;
      }
      $("#abs-x").value = fmt(eef.position_m[0], 4);
      $("#abs-y").value = fmt(eef.position_m[1], 4);
      $("#abs-z").value = fmt(eef.position_m[2], 4);
      $("#abs-roll").value = fmt(eef.euler_deg[0], 2);
      $("#abs-pitch").value = fmt(eef.euler_deg[1], 2);
      $("#abs-yaw").value = fmt(eef.euler_deg[2], 2);
      $("#abs-qx").value = fmt(eef.quaternion_xyzw[0], 5);
      $("#abs-qy").value = fmt(eef.quaternion_xyzw[1], 5);
      $("#abs-qz").value = fmt(eef.quaternion_xyzw[2], 5);
      $("#abs-qw").value = fmt(eef.quaternion_xyzw[3], 5);
    }

    function fillHeadFromLive() {
      const head = latestState && latestState.head;
      if (!head) return;
      const p = Math.round(head.pitch_deg * 10) / 10;
      const y = Math.round(head.yaw_deg * 10) / 10;
      $("#head-pitch-num").value = p;
      $("#head-pitch-range").value = p;
      $("#head-yaw-num").value = y;
      $("#head-yaw-range").value = y;
      headEditorSeeded = true;
    }

    // ── Render Live State ────────────────────────────────────────────────────

    function renderJointTelemetry(containerId, valuesDeg, offset) {
      const el = $(containerId);
      if (!el) return;
      const lower = (defaults && defaults.joints && defaults.joints.lower_deg) || [];
      const upper = (defaults && defaults.joints && defaults.joints.upper_deg) || [];
      if (!valuesDeg || valuesDeg.length !== 7) {
        el.innerHTML = `<div class="empty-hint">等待关节反馈...</div>`;
        return;
      }
      el.innerHTML = valuesDeg
        .map((deg, i) => {
          const lo = lower[offset + i] ?? -180;
          const hi = upper[offset + i] ?? 180;
          const pct = Math.max(0, Math.min(100, ((deg - lo) / (hi - lo)) * 100));
          return `
            <div class="joint-item">
              <span class="joint-item-name">${JOINT_LABELS[i]}</span>
              <progress max="100" value="${pct}"></progress>
              <span class="joint-item-val">${fmt(deg, 1)}°</span>
            </div>
          `;
        })
        .join("");
    }

    function renderState(state) {
      latestState = state;
      if (!defaults && state.defaults) {
        defaults = state.defaults;
        renderJointEditors();
      }

      const connected = Boolean(state.connected);
      const busy = Boolean(state.motion && state.motion.busy);
      const readiness = state.motion_readiness || {};

      if (!connected) {
        setGlobalConnection("offline", "机器人离线");
      } else if (busy) {
        setGlobalConnection("busy", `${state.serial || "TRON2"} · 执行中`);
      } else if (readiness.ready) {
        setGlobalConnection("online", `${state.serial || "TRON2"} · 已就绪`);
      } else {
        setGlobalConnection("busy", `${state.serial || "TRON2"} · 未就绪`);
      }

      $("#m-serial").textContent = state.serial || "未连接";
      const modeEl = $("#m-mode");
      const mode = state.robot_status && state.robot_status.working_mode;
      modeEl.textContent = mode || "—";
      modeEl.className = `metric-value ${mode === "developer_mode" ? "ok" : "warn"}`;

      const motorEl = $("#m-motor");
      if (state.robot_status) {
        const motor = state.robot_status.motor || "—";
        const col = state.robot_status.collision_enable ? "碰撞保护开" : "碰撞保护关";
        motorEl.textContent = `${motor} / ${col}`;
        motorEl.className = `metric-value ${motor === "OK" && state.robot_status.collision_enable ? "ok" : "warn"}`;
      } else {
        motorEl.textContent = "—";
        motorEl.className = "metric-value";
      }

      const bat = state.battery;
      $("#m-battery").textContent = bat && bat.soc !== null ? `${bat.soc}%` : "—";
      $("#m-rtt").textContent = state.rtt_ms !== null && state.rtt_ms !== undefined ? `${state.rtt_ms} ms` : "—";

      const motEl = $("#m-motion");
      if (!connected) {
        motEl.textContent = "离线";
        motEl.className = "metric-value err";
      } else if (busy) {
        motEl.textContent = `执行中: ${state.motion.active.action}`;
        motEl.className = "metric-value warn";
      } else if (!readiness.ready) {
        motEl.textContent = readiness.reason || "未就绪";
        motEl.className = "metric-value warn";
      } else {
        motEl.textContent = "空闲就绪";
        motEl.className = "metric-value ok";
      }

      // EEF telemetry
      for (const side of ["left", "right"]) {
        const eef = state.eef && state.eef[side];
        $(`#t-${side}-x`).textContent = eef ? fmt(eef.position_mm[0], 1) : "—";
        $(`#t-${side}-y`).textContent = eef ? fmt(eef.position_mm[1], 1) : "—";
        $(`#t-${side}-z`).textContent = eef ? fmt(eef.position_mm[2], 1) : "—";
        $(`#t-${side}-rpy`).textContent = eef
          ? `${fmt(eef.euler_deg[0], 1)}°, ${fmt(eef.euler_deg[1], 1)}°, ${fmt(eef.euler_deg[2], 1)}°`
          : "—";
        $(`#t-${side}-quat`).textContent = eef
          ? eef.quaternion_xyzw.map((v) => fmt(v, 3)).join(", ")
          : "—";
      }

      // Head telemetry
      if (state.head) {
        $("#t-head-pitch").textContent = `${fmt(state.head.pitch_deg, 2)}°`;
        $("#t-head-yaw").textContent = `${fmt(state.head.yaw_deg, 2)}°`;
        if (!headEditorSeeded) fillHeadFromLive();
      } else {
        $("#t-head-pitch").textContent = "—";
        $("#t-head-yaw").textContent = "—";
      }

      // Gripper telemetry
      if (state.grippers) {
        for (const side of ["left", "right"]) {
          const g = state.grippers[side];
          $(`#t-grip-${side}`).textContent = g ? `${fmt(g.opening_mm, 1)} mm (${fmt(g.opening_pct, 0)}%)` : "—";
          $(`#t-grip-${side}-bar`).style.width = g ? `${Math.max(0, Math.min(100, g.opening_pct))}%` : "0%";
        }
      }

      // Joint telemetry
      if (state.joints) {
        renderJointTelemetry("#t-joints-left", state.joints.left_deg, 0);
        renderJointTelemetry("#t-joints-right", state.joints.right_deg, 7);
        const all = [...state.joints.left_deg, ...state.joints.right_deg];
        for (let i = 0; i < 14; i++) {
          const curEl = $(`#je-cur-${i}`);
          if (curEl) curEl.textContent = `${fmt(all[i], 1)}°`;
        }
        if (!jointsEditorSeeded) fillJointInputsFromLive();
      }

      updateMotionButtonsState();
    }

    async function fetchState(fresh = false) {
      if (!alive) return;
      if (!fresh && stateFetching) return;
      stateFetching = true;
      try {
        const data = await apiRequest(`/api/robot/state?fresh=${fresh ? "true" : "false"}`, {
          timeoutMs: fresh ? 8000 : 4000,
        });
        if (alive) renderState(data);
      } catch (err) {
        if (alive) setGlobalConnection("offline", "后端无响应");
      } finally {
        stateFetching = false;
      }
    }

    async function fetchHistory() {
      if (!alive || historyFetching) return;
      historyFetching = true;
      try {
        const data = await apiRequest("/api/robot/history?limit=30", { timeoutMs: 4000 });
        const list = $("#action-history");
        if (!list) return;
        const items = data.items || [];
        if (!items.length) {
          list.innerHTML = `<div class="empty-hint">暂无执行记录</div>`;
          return;
        }
        list.innerHTML = items
          .map(
            (item) => `
          <div class="history-item">
            <div class="history-main">
              <div class="history-head">
                <strong>${escapeHtml(item.action)}</strong>
                <span class="badge badge-${escapeHtml(item.status)}">${escapeHtml(item.status)}</span>
              </div>
              <div>${escapeHtml(item.summary || JSON.stringify(item.params || {}))}</div>
            </div>
            <div class="history-meta">${escapeHtml((item.timestamp || "").slice(11, 19))} · ${item.elapsed_s ?? "—"}s</div>
          </div>
        `
          )
          .join("");
      } catch {
        // Ignore transient poll errors.
      } finally {
        historyFetching = false;
      }
    }

    // ── Event Binding ────────────────────────────────────────────────────────

    function bindSegmented(selector, onChange) {
      const container = $(selector);
      if (!container) return;
      container.querySelectorAll("button").forEach((btn) => {
        btn.addEventListener("click", () => {
          container.querySelectorAll("button").forEach((b) => b.classList.remove("active"));
          btn.classList.add("active");
          onChange(btn.dataset.val);
        });
      });
    }

    // Sub-tabs
    $$("#control-subtabs .subtab").forEach((btn) => {
      btn.addEventListener("click", () => {
        activeSubtab = btn.dataset.subtab;
        $$("#control-subtabs .subtab").forEach((b) => b.classList.toggle("active", b === btn));
        ["eef", "joints", "gripper", "head"].forEach((id) => {
          const pane = $(`#pane-${id}`);
          if (pane) pane.hidden = id !== activeSubtab;
        });
      });
    });

    // Global toolbar buttons
    $("#btn-refresh-state").addEventListener("click", async () => {
      await fetchState(true);
      await fetchHistory();
      toast("已刷新实时状态", "ok", 1800);
    });

    $("#btn-refresh-history").addEventListener("click", fetchHistory);

    $("#btn-reset-all").addEventListener("click", () => {
      runCommand("全部回默认", "/api/robot/reset-all", {});
    });

    $("#btn-cancel-motion").addEventListener("click", async () => {
      try {
        const res = await apiRequest("/api/robot/cancel", { method: "POST", body: "{}" });
        toast(res.message || "已发送取消信号", "warn");
      } catch (err) {
        toast(`取消失败：${err.message}`, "err");
      }
    });

    // Cameras controls
    bindSegmented("#cam-fps-seg", (val) => {
      cameraFps = val;
      window.localStorage.setItem("rua_cam_fps_v2", val);
      startCameraStreams();
      if (latestState) renderState(latestState);
      toast(`相机帧率已切换为 ${val === "native" ? "原生 FPS" : val + " FPS"}`, "info", 1800);
    });

    bindSegmented("#cam-scale-seg", (val) => {
      cameraScale = val;
      window.localStorage.setItem("rua_cam_scale", val);
      startCameraStreams();
      if (latestState) renderState(latestState);
      toast(`相机分辨率已切换为 ${val === "half" ? "半分辨率 (1/2)" : "全分辨率"}`, "info", 1800);
    });

    $("#btn-toggle-streams").addEventListener("click", (e) => {
      streamsPaused = !streamsPaused;
      e.currentTarget.textContent = streamsPaused ? "恢复实时流" : "暂停实时流";
      startCameraStreams();
    });

    $("#btn-reload-streams").addEventListener("click", () => {
      streamsPaused = false;
      $("#btn-toggle-streams").textContent = "暂停实时流";
      startCameraStreams();
      toast("已重新连接三路视频流", "info", 1800);
    });

    $$("[data-snap-cam]").forEach((btn) => {
      btn.addEventListener("click", (e) => {
        e.stopPropagation();
        const key = btn.dataset.snapCam;
        const link = document.createElement("a");
        link.href = `/api/robot/cameras/${key}/snapshot?scale=${encodeURIComponent(cameraScale)}&t=${Date.now()}`;
        link.download = `tron2_${key}_${cameraScale}_${Date.now()}.jpg`;
        link.click();
      });
    });

    // EEF controls
    bindSegmented("#eef-arm-seg", (val) => {
      eefArm = val;
    });
    bindSegmented("#eef-frame-seg", (val) => {
      eefFrame = val;
    });
    bindSegmented("#eef-step-seg", (val) => {
      eefPosStepMm = Number(val);
    });
    bindSegmented("#eef-rot-seg", (val) => {
      eefRotStepDeg = Number(val);
    });
    bindSegmented("#abs-ori-seg", (val) => {
      absOriMode = val;
      $("#abs-euler-fields").hidden = val !== "euler";
      $("#abs-quat-fields").hidden = val !== "quat";
    });

    $$("[data-jog]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const axis = btn.dataset.jog;
        const dir = Number(btn.dataset.dir);
        const payload = { arm: eefArm, frame: eefFrame };
        if (axis.startsWith("d")) {
          payload[`${axis}_mm`] = dir * eefPosStepMm;
        } else {
          payload[`${axis}_deg`] = dir * eefRotStepDeg;
        }
        runCommand(`末端点动 ${axis.toUpperCase()}`, "/api/robot/eef/delta", payload);
      });
    });

    $("#btn-zero-delta").addEventListener("click", () => {
      ["#in-dx", "#in-dy", "#in-dz", "#in-rx", "#in-ry", "#in-rz"].forEach((id) => {
        $(id).value = "0";
      });
    });

    $("#btn-exec-delta").addEventListener("click", () => {
      runCommand("末端相对增量", "/api/robot/eef/delta", {
        arm: eefArm,
        frame: eefFrame,
        dx_mm: Number($("#in-dx").value || 0),
        dy_mm: Number($("#in-dy").value || 0),
        dz_mm: Number($("#in-dz").value || 0),
        rx_deg: Number($("#in-rx").value || 0),
        ry_deg: Number($("#in-ry").value || 0),
        rz_deg: Number($("#in-rz").value || 0),
      });
    });

    $("#btn-fill-abs-pose").addEventListener("click", fillAbsPoseFromLive);

    $("#btn-exec-abs-pose").addEventListener("click", () => {
      const xyzRaw = [$("#abs-x").value.trim(), $("#abs-y").value.trim(), $("#abs-z").value.trim()];
      if (xyzRaw.some((s) => s === "")) {
        toast("请先填写或点击「读取当前位姿」填入 X/Y/Z 坐标 (单位：m)", "warn");
        return;
      }
      const xyz = xyzRaw.map(Number);
      if (xyz.some((v) => !Number.isFinite(v))) {
        toast("X/Y/Z 坐标必须是有效数字 (m)", "warn");
        return;
      }
      const payload = { arm: eefArm, position_m: xyz };
      if (absOriMode === "euler") {
        const rpyRaw = [$("#abs-roll").value.trim(), $("#abs-pitch").value.trim(), $("#abs-yaw").value.trim()];
        const nonEmpty = rpyRaw.filter((s) => s !== "").length;
        if (nonEmpty === 3) {
          const rpy = rpyRaw.map(Number);
          if (rpy.some((v) => !Number.isFinite(v))) {
            toast("Roll / Pitch / Yaw 必须是有效数字 (°)", "warn");
            return;
          }
          payload.euler_deg = rpy;
        } else if (nonEmpty > 0) {
          toast("欧拉角请同时填满 Roll / Pitch / Yaw，或全部留空以保持当前姿态", "warn");
          return;
        }
      } else {
        const qRaw = [
          $("#abs-qx").value.trim(),
          $("#abs-qy").value.trim(),
          $("#abs-qz").value.trim(),
          $("#abs-qw").value.trim(),
        ];
        const nonEmpty = qRaw.filter((s) => s !== "").length;
        if (nonEmpty === 4) {
          const q = qRaw.map(Number);
          if (q.some((v) => !Number.isFinite(v))) {
            toast("四元数 qx / qy / qz / qw 必须是有效数字", "warn");
            return;
          }
          payload.quaternion_xyzw = q;
        } else if (nonEmpty > 0) {
          toast("四元数请同时填满 qx / qy / qz / qw，或全部留空以保持当前姿态", "warn");
          return;
        }
      }
      runCommand("末端绝对位姿", "/api/robot/eef/pose", payload);
    });

    // Joints controls
    bindSegmented("#joints-arm-seg", (val) => {
      jointsArmMode = val;
      renderJointEditors();
    });
    bindSegmented("#joints-step-seg", (val) => {
      jointNudgeStep = Number(val);
    });

    $$("[data-default-arm]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const arm = btn.dataset.defaultArm;
        runCommand(`关节回默认 (${arm})`, "/api/robot/joints/default", { arm });
      });
    });

    $("#btn-fill-joints").addEventListener("click", fillJointInputsFromLive);

    $("#btn-exec-joints").addEventListener("click", () => {
      if ($$("#pane-joints input[type=number]").some((el) => el.id.startsWith("je-num-") && !el.value.trim())) return toast("请填完整关节角度", "warn");
      const durRaw = $("#joints-duration").value.trim();
      const payload = { duration_s: durRaw ? Number(durRaw) : null };
      if (jointsArmMode === "left" || jointsArmMode === "both") {
        payload.left_deg = [0, 1, 2, 3, 4, 5, 6].map((i) => Number($(`#je-num-${i}`).value));
      }
      if (jointsArmMode === "right" || jointsArmMode === "both") {
        payload.right_deg = [7, 8, 9, 10, 11, 12, 13].map((i) => Number($(`#je-num-${i}`).value));
      }
      runCommand("关节目标运动", "/api/robot/joints/move", payload);
    });

    // Gripper controls
    bindSegmented("#gripper-side-seg", (val) => {
      gripperSide = val;
    });

    const gripRange = $("#grip-opening-range");
    const gripNum = $("#grip-opening-num");
    gripRange.addEventListener("input", () => {
      gripNum.value = gripRange.value;
    });
    gripNum.addEventListener("input", () => {
      gripRange.value = gripNum.value;
    });

    $("#btn-grip-default").addEventListener("click", () => {
      gripNum.value = "0";
      gripRange.value = "0";
      runCommand("夹爪回默认闭合", "/api/robot/gripper/default", {
        side: gripperSide,
        speed: Number($("#grip-speed").value || 30),
        force: Number($("#grip-force").value || 30),
      });
    });

    $$("[data-grip-preset]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const mm = Number(btn.dataset.gripPreset);
        gripNum.value = String(mm);
        gripRange.value = String(mm);
        runCommand(`夹爪设定 ${mm}mm`, "/api/robot/gripper/set", {
          side: gripperSide,
          opening_mm: mm,
          speed: Number($("#grip-speed").value || 30),
          force: Number($("#grip-force").value || 30),
        });
      });
    });

    $("#btn-exec-gripper").addEventListener("click", () => {
      runCommand("夹爪控制", "/api/robot/gripper/set", {
        side: gripperSide,
        opening_mm: gripNum.value !== "" ? Number(gripNum.value) : null,
        speed: Number($("#grip-speed").value || 30),
        force: Number($("#grip-force").value || 30),
      });
    });

    // Head controls
    const hpRange = $("#head-pitch-range");
    const hpNum = $("#head-pitch-num");
    const hyRange = $("#head-yaw-range");
    const hyNum = $("#head-yaw-num");
    hpRange.addEventListener("input", () => {
      hpNum.value = hpRange.value;
    });
    hpNum.addEventListener("input", () => {
      hpRange.value = hpNum.value;
    });
    hyRange.addEventListener("input", () => {
      hyNum.value = hyRange.value;
    });
    hyNum.addEventListener("input", () => {
      hyRange.value = hyNum.value;
    });

    $("#btn-fill-head").addEventListener("click", fillHeadFromLive);

    $("#btn-head-default").addEventListener("click", () => {
      hpNum.value = "-50";
      hpRange.value = "-50";
      hyNum.value = "0";
      hyRange.value = "0";
      runCommand("头部回默认 (-50°, 0°)", "/api/robot/head/default", {});
    });

    $("#btn-head-level").addEventListener("click", () => {
      hpNum.value = "0";
      hpRange.value = "0";
      hyNum.value = "0";
      hyRange.value = "0";
      runCommand("头部平视 (0°, 0°)", "/api/robot/head/move", { pitch_deg: 0, yaw_deg: 0 });
    });

    $$("[data-head-nudge]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const axis = btn.dataset.headNudge;
        const delta = Number(btn.dataset.delta);
        const curPitch = latestState && latestState.head ? latestState.head.pitch_deg : Number(hpNum.value || -50);
        const curYaw = latestState && latestState.head ? latestState.head.yaw_deg : Number(hyNum.value || 0);
        const targetPitch = Math.max(-60, Math.min(45, axis === "pitch" ? curPitch + delta : curPitch));
        const targetYaw = Math.max(-88, Math.min(88, axis === "yaw" ? curYaw + delta : curYaw));
        hpNum.value = targetPitch.toFixed(1);
        hpRange.value = targetPitch.toFixed(1);
        hyNum.value = targetYaw.toFixed(1);
        hyRange.value = targetYaw.toFixed(1);
        runCommand("头部点动", "/api/robot/head/move", {
          pitch_deg: Math.round(targetPitch * 10) / 10,
          yaw_deg: Math.round(targetYaw * 10) / 10,
        });
      });
    });

    $("#btn-exec-head").addEventListener("click", () => {
      const durRaw = $("#head-duration").value.trim();
      runCommand("头部转动", "/api/robot/head/move", {
        pitch_deg: hpNum.value !== "" ? Number(hpNum.value) : null,
        yaw_deg: hyNum.value !== "" ? Number(hyNum.value) : null,
        duration_s: durRaw ? Number(durRaw) : null,
      });
    });

    // ── Start Lifecycle ──────────────────────────────────────────────────────

    startCameraStreams();
    fetchState(false);
    fetchHistory();
    pollTimer = window.setInterval(() => fetchState(false), 600);
    historyTimer = window.setInterval(fetchHistory, 3000);

    signal.addEventListener("abort", () => {
      alive = false;
      clearInterval(pollTimer);
      clearInterval(historyTimer);
    }, { once: true });
}
