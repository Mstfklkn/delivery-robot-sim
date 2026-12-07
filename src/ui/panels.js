/**
 * Static dashboard markup. Contains no simulation data — values are written later via
 * textContent through [data-bind] elements. Buttons carry [data-command].
 */

const ROBOT_STATUS = `
  <section class="card">
    <h2 class="card__title">Robot status</h2>
    <dl class="kv">
      <dt>Control source</dt><dd><span class="chip" data-bind="mode">—</span></dd>
      <dt>Position x / y</dt><dd><span data-bind="x">—</span> / <span data-bind="y">—</span> m</dd>
      <dt>Heading</dt><dd><span data-bind="heading">—</span>°</dd>
      <dt>Linear velocity</dt><dd><span data-bind="v">—</span> m/s</dd>
      <dt>Angular velocity</dt><dd><span data-bind="omega">—</span> °/s</dd>
      <dt>Odometer</dt><dd><span data-bind="odometer">—</span> m</dd>
    </dl>
  </section>`

const SAFETY = `
  <section class="card card--safety">
    <h2 class="card__title">Safety <small>E-stop › obstacle › source › motors</small></h2>
    <div class="btn-row">
      <button class="btn btn--estop" data-command="estop">EMERGENCY STOP</button>
      <button class="btn" data-command="resetEstop">Reset E-stop…</button>
    </div>
    <dl class="kv">
      <dt>Safety state</dt><dd><span class="chip" data-bind="safetyStateCard">—</span></dd>
      <dt>E-stop latch</dt><dd><span class="chip" data-bind="estopLatch">—</span></dd>
      <dt>Control source</dt><dd><span class="chip" data-bind="controlSource">—</span></dd>
      <dt>Blocked by</dt><dd><span class="mono" data-bind="blockedBy">—</span></dd>
    </dl>
    <div class="ultra">
      <div class="motor__head">
        <span class="motor__name">HC-SR04 <small class="mono dim">TRIG D12 · ECHO D13</small></span>
        <span class="mono"><span data-bind="ultraDistance">—</span> <span class="chip chip--sm" data-bind="ultraStatus">—</span></span>
      </div>
      <div class="bar bar--ultra">
        <div class="bar__fill bar__fill--ultra" data-bind="ultraBar"></div>
        <div class="bar__tick" data-bind="ultraStopTick" title="stop distance"></div>
        <div class="bar__tick bar__tick--clear" data-bind="ultraClearTick" title="resume distance"></div>
      </div>
      <div class="motor__foot mono">
        <span>0</span>
        <span>stop ≤ <span data-bind="ultraStopCm">15</span> · resume ≥ <span data-bind="ultraClearCm">20</span> cm</span>
        <span><span data-bind="ultraScaleCm">50</span> cm</span>
      </div>
    </div>
    <dl class="kv kv--tight">
      <dt>Obstacle</dt><dd><span class="chip" data-bind="obstacleDetected">—</span></dd>
      <dt>Sensor</dt><dd><span class="chip" data-bind="sensorValidity">—</span></dd>
    </dl>
    <p class="last-event" data-bind="lastSafetyEvent">—</p>
    <div class="btn-row">
      <button class="btn" data-command="placeObstacle">Place obstacle ahead</button>
      <button class="btn" data-command="clearObstacles">Remove placed</button>
      <button class="btn" data-command="toggleCart">Service cart</button>
      <button class="btn" data-command="toggleFault">Sensor fault</button>
    </div>
  </section>`

const ARDUINO_LINK = `
  <section class="card card--lcd" data-panel="arduino-link">
    <h2 class="card__title">Arduino 2 · LCD <small>A1 A3 → A2 D2 · 9600 baud</small></h2>
    <div class="lcd" role="img" aria-label="Arduino 2 16x2 LCD">
      <div class="lcd__row" data-bind="lcdRow0" data-testid="lcd-row-0">                </div>
      <div class="lcd__row" data-bind="lcdRow1" data-testid="lcd-row-1">                </div>
    </div>
    <div class="btn-row">
      <button class="btn btn--primary" data-command="lcdButton" title="Arduino 2 D4: next screen">D4 · next screen</button>
      <button class="btn" data-command="toggleLink" data-bind="linkCutBtn">Cut link</button>
      <button class="btn" data-command="toggleLinkNoise" data-bind="linkNoiseBtn">Noise on</button>
      <button class="btn" data-command="stallArduino2" title="Arduino 2 skips its loop for 2 s: the receive buffer overflows">Stall A2 2 s</button>
    </div>
    <dl class="kv kv--tight">
      <dt>Screen</dt><dd><span class="mono" data-bind="lcdScreen">—</span></dd>
      <dt>Link (Arduino 2)</dt><dd><span class="chip" data-bind="lcdLink">—</span> <span class="mono dim" data-bind="lcdRxAge"></span></dd>
      <dt>State known</dt><dd><span class="mono" data-bind="lcdState">—</span></dd>
      <dt>Frames</dt><dd class="mono">ok <span data-bind="lcdValid">0</span> · rejected <span data-bind="lcdErrors">0</span> (<span data-bind="lcdLastError">OK</span>) · overflows <span data-bind="lcdOverflows">0</span> · losses <span data-bind="lcdLosses">0</span></dd>
      <dt>Wire</dt><dd class="mono">sent <span data-bind="wireSent">0</span> B · lost <span data-bind="wireLost">0</span> · corrupted <span data-bind="wireCorrupted">0</span> · dropped <span data-bind="wireDropped">0</span></dd>
      <dt>Arduino 1 queue</dt><dd class="mono"><span data-bind="a1Pending">0</span> B · periodic dropped <span data-bind="a1Dropped">0</span></dd>
    </dl>
    <p class="dim small">Simulated. Arduino 1's telemetry queue and Arduino 2's parser/LCD logic are ported from the firmware and checked against it by a golden replay; the events come from watching the simulated robot (outside a delivery mission it reports IDLE). Not a hardware or Tinkercad result.</p>
  </section>`

const NAVIGATION = `
  <section class="card">
    <h2 class="card__title">Navigation <small>graph route planning</small></h2>
    <dl class="kv">
      <dt>Scene</dt>
      <dd>
        <select class="select" data-control="scene" aria-label="Scene">
          <option value="line">Line route</option>
          <option value="network">Warehouse network</option>
        </select>
      </dd>
      <dt>Destination</dt>
      <dd><select class="select" data-control="destination" aria-label="Navigation destination"></select></dd>
    </dl>
    <div class="btn-row">
      <button class="btn btn--primary" data-command="navigate">Navigate</button>
      <button class="btn" data-command="startMission">Start mission</button>
      <button class="btn" data-command="restartNav">Restart</button>
      <button class="btn" data-command="stopNav">Stop</button>
      <button class="btn" data-command="clearBlocked">Clear blocked</button>
    </div>
    <dl class="kv">
      <dt>Mission</dt><dd><span class="chip" data-bind="missionStatus">—</span></dd>
      <dt>Mission plan</dt><dd class="wrap" data-bind="missionPlan">—</dd>
      <dt>Navigation</dt><dd><span class="chip" data-bind="navStatus">—</span></dd>
      <dt>Target</dt><dd data-bind="navTarget">—</dd>
      <dt>Planned route</dt><dd class="wrap" data-bind="navRoute">—</dd>
      <dt>Segment</dt><dd data-bind="navSegment">—</dd>
      <dt>Next decision</dt><dd><span class="chip" data-bind="navDecision">—</span></dd>
      <dt>Expecting</dt><dd data-bind="navExpected">—</dd>
      <dt>Recovery</dt><dd><span class="chip" data-bind="navRecovery">—</span></dd>
      <dt>Blocked segments</dt><dd data-bind="navBlocked">0</dd>
      <dt>Recalculations</dt><dd data-bind="navRecalcs">0</dd>
    </dl>
    <p class="last-event" data-bind="navLastEvent">—</p>
  </section>`

const PACKAGES = `
  <section class="card">
    <h2 class="card__title">Packages <small>pickup · transport · delivery</small></h2>
    <ol class="progress" data-bind="missionProgress" aria-label="Mission progress"></ol>
    <dl class="kv">
      <dt>Package</dt>
      <dd><select class="select" data-control="package" aria-label="Package"></select></dd>
      <dt>Deliver to</dt>
      <dd><select class="select" data-control="packageDestination" aria-label="Package destination"></select></dd>
    </dl>
    <div class="btn-row">
      <button class="btn btn--primary" data-command="startDelivery">Start delivery</button>
      <button class="btn" data-command="createPackage">Create package</button>
      <button class="btn" data-command="resetMission">Reset mission</button>
    </div>
    <div class="btn-row">
      <button class="btn" data-command="gripperOpen">Open jaws</button>
      <button class="btn" data-command="gripperClose">Close jaws</button>
    </div>
    <dl class="kv">
      <dt>Package ID</dt><dd data-bind="pkgId">—</dd>
      <dt>Package state</dt><dd><span class="chip" data-bind="pkgState">—</span></dd>
      <dt>Mission state</dt><dd><span class="chip" data-bind="deliveryState">—</span></dd>
      <dt>Pickup</dt><dd data-bind="pickupStatus">—</dd>
      <dt>Gripper</dt><dd><span data-bind="pkgGripperAngle">—</span>° <span class="chip chip--sm" data-bind="pkgGripperState">—</span></dd>
      <dt>Grip force</dt><dd><span data-bind="gripForce">0.0</span> N</dd>
      <dt>Payload</dt><dd><span data-bind="payload">0.00</span> / <span data-bind="maxPayload">—</span> kg</dd>
      <dt>Carrying</dt><dd><span class="chip" data-bind="carrying">—</span></dd>
      <dt>Delivery</dt><dd><span class="chip" data-bind="deliveryConfirm">—</span></dd>
      <dt>Failures / retries</dt><dd data-bind="pkgFailures">0</dd>
    </dl>
    <p class="last-event" data-bind="pkgLastEvent">—</p>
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
      <tr><td><kbd>V</kbd></td><td>Sensor view</td><td><kbd>B</kbd></td><td>Place obstacle</td></tr>
      <tr><td><kbd>Esc</kbd><kbd>X</kbd></td><td colspan="3"><strong class="danger">Emergency stop</strong> (latched — reset in the Safety panel)</td></tr>
    </table>
  </section>`

const EVENT_LOG = `
  <section class="card card--grow">
    <h2 class="card__title">Event log <button class="link" data-command="clearLog">clear</button></h2>
    <ol class="log" data-bind="log"></ol>
  </section>`

export const PANEL_HTML = [ROBOT_STATUS, SAFETY, ARDUINO_LINK, NAVIGATION, PACKAGES, AUTONOMY, SENSORS, MOTORS, GRIPPER, PARAMETERS, CONTROLS, EVENT_LOG].join('')
