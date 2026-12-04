/**
 * Static dashboard markup. Contains no simulation data — values are written later via
 * textContent through [data-bind] elements. Buttons carry [data-command].
 */

const ROBOT_STATUS = `
  <section class="card">
    <h2 class="card__title">Robot status</h2>
    <dl class="kv">
      <dt>Control mode</dt><dd><span class="chip" data-bind="mode">—</span></dd>
      <dt>Position x / y</dt><dd><span data-bind="x">—</span> / <span data-bind="y">—</span> m</dd>
      <dt>Heading</dt><dd><span data-bind="heading">—</span>°</dd>
      <dt>Linear velocity</dt><dd><span data-bind="v">—</span> m/s</dd>
      <dt>Angular velocity</dt><dd><span data-bind="omega">—</span> °/s</dd>
      <dt>Odometer</dt><dd><span data-bind="odometer">—</span> m</dd>
    </dl>
  </section>`

const AUTONOMY = `
  <section class="card">
    <h2 class="card__title">Line following</h2>
    <div class="btn-row">
      <button class="btn btn--primary" data-command="autoOn">Start line following</button>
      <button class="btn" data-command="autoOff">Stop</button>
      <button class="btn" data-command="reset">Reset to start</button>
    </div>
    <dl class="kv">
      <dt>Controller</dt>
      <dd>
        <select class="select" data-control="controllerMode" aria-label="Line controller mode">
          <option value="SIMPLE">SIMPLE (on/off)</option>
          <option value="PID">PID (analog)</option>
        </select>
      </dd>
      <dt>Follower state</dt><dd><span class="chip" data-bind="followerStatus">—</span></dd>
      <dt>Line</dt><dd><span class="chip" data-bind="lineStatus">—</span></dd>
      <dt>Line error</dt><dd><span data-bind="lineError">—</span></dd>
      <dt>Delivery marker</dt><dd><span class="chip" data-bind="markerStatus">—</span></dd>
    </dl>
  </section>`

const ldrRow = (side, label, pin) => `
  <div class="ldr">
    <div class="motor__head">
      <span class="motor__name">${label} <small class="mono dim">${pin}</small></span>
      <span class="mono"><span data-bind="${side}Ldr">—</span> <span class="chip chip--sm" data-bind="${side}LdrState">—</span></span>
    </div>
    <div class="bar bar--ldr">
      <div class="bar__fill bar__fill--ldr" data-bind="${side}LdrBar"></div>
      <div class="bar__tick" data-bind="${side}LdrTick" title="threshold"></div>
    </div>
  </div>`

const SENSORS = `
  <section class="card">
    <h2 class="card__title">Line sensors <small>LDR · 0–1023 · white high</small></h2>
    ${ldrRow('left', 'Left LDR', 'A0')}
    ${ldrRow('right', 'Right LDR', 'A1')}
    <dl class="kv kv--tight">
      <dt>Threshold</dt><dd><span data-bind="ldrThreshold">—</span> ADC</dd>
    </dl>
  </section>`

const MOTORS = `
  <section class="card">
    <h2 class="card__title">Drive motors <small>L293D · EN1 D3 / EN2 D11</small></h2>
    ${['left', 'right'].map((side) => `
      <div class="motor">
        <div class="motor__head">
          <span class="motor__name">${side === 'left' ? 'Left' : 'Right'}</span>
          <span class="mono"><span data-bind="${side}Pwm">0</span> PWM</span>
        </div>
        <div class="bar bar--bipolar"><div class="bar__fill" data-bind="${side}Bar"></div></div>
        <div class="motor__foot mono">
          <span><span data-bind="${side}Speed">0.000</span> m/s</span>
          <span><span data-bind="${side}Rpm">0</span> rpm</span>
        </div>
      </div>`).join('')}
  </section>`

const GRIPPER = `
  <section class="card">
    <h2 class="card__title">Gripper <small>Servo D8</small></h2>
    <dl class="kv">
      <dt>Servo angle</dt><dd><span data-bind="servoAngle">—</span>° → <span data-bind="servoTarget">—</span>°</dd>
      <dt>State</dt><dd><span class="chip" data-bind="gripperState">—</span></dd>
    </dl>
  </section>`

const PARAMETERS = `
  <section class="card">
    <h2 class="card__title">Parameters</h2>
    <div data-bind="params"></div>
    <p class="param-error" data-bind="paramError" role="alert"></p>
  </section>`

const CONTROLS = `
  <section class="card">
    <h2 class="card__title">Manual controls</h2>
    <div class="btn-row">
      <button class="btn" data-command="pause" data-bind="pauseBtn">Pause</button>
      <button class="btn" data-command="gripper">Gripper</button>
      <button class="btn" data-command="camera">Camera: <span data-bind="cameraMode">follow</span></button>
      <button class="btn" data-command="sensors">Sensor view</button>
    </div>
    <table class="keys">
      <tr><td><kbd>W</kbd><kbd>↑</kbd></td><td>Forward</td><td><kbd>S</kbd><kbd>↓</kbd></td><td>Reverse</td></tr>
      <tr><td><kbd>A</kbd><kbd>←</kbd></td><td>Turn left</td><td><kbd>D</kbd><kbd>→</kbd></td><td>Turn right</td></tr>
      <tr><td><kbd>Space</kbd></td><td>Stop</td><td><kbd>L</kbd></td><td>Line follow</td></tr>
      <tr><td><kbd>G</kbd></td><td>Gripper</td><td><kbd>R</kbd></td><td>Reset</td></tr>
      <tr><td><kbd>P</kbd></td><td>Pause</td><td><kbd>C</kbd></td><td>Camera</td></tr>
      <tr><td><kbd>V</kbd></td><td>Sensor view</td><td></td><td></td></tr>
    </table>
  </section>`

const EVENT_LOG = `
  <section class="card card--grow">
    <h2 class="card__title">Event log <button class="link" data-command="clearLog">clear</button></h2>
    <ol class="log" data-bind="log"></ol>
  </section>`

export const PANEL_HTML = [ROBOT_STATUS, AUTONOMY, SENSORS, MOTORS, GRIPPER, PARAMETERS, CONTROLS, EVENT_LOG].join('')
