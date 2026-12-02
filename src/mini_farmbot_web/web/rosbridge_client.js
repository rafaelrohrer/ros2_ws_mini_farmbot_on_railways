// Minimaler rosbridge-Client ohne externe Bibliotheken.
//
// Spricht das rosbridge-v2-Protokoll (JSON ueber WebSocket) von rosbridge_suite:
//   subscribe / publish            -> Topics abonnieren
//   call_service / service_response -> Services aufrufen
//   send_action_goal / action_feedback / action_result / cancel_action_goal -> ROS-2-Actions
// Protokoll: https://github.com/RobotWebTools/rosbridge_suite/blob/ros2/ROSBRIDGE_PROTOCOL.md
//
// Warum kein roslib.js: roslib 1.x unterstuetzt keine ROS-2-Actions, roslib 2.x braucht ein
// Build-Werkzeug (mehrere npm-Abhaengigkeiten). Dieser Client laeuft direkt im Browser und offline.

const GOAL_STATUS_SUCCEEDED = 4;

class RosbridgeClient {
  constructor(url, { reconnectDelayMs = 3000 } = {}) {
    this.url = url;
    this.reconnectDelayMs = reconnectDelayMs;
    this.socket = null;
    this.nextId = 0;
    this.handlers = new Map();       // id -> Callback fuer Service-Antworten und Actions
    this.subscriptions = new Map();  // topic -> { type, callbacks[] }
    this.listeners = { open: [], close: [] };
    this.connect();
  }

  get connected() {
    return this.socket !== null && this.socket.readyState === WebSocket.OPEN;
  }

  on(event, callback) {
    this.listeners[event].push(callback);
  }

  connect() {
    this.socket = new WebSocket(this.url);
    this.socket.onopen = () => {
      // Abos nach einem Neuaufbau der Verbindung wiederherstellen
      for (const [topic, sub] of this.subscriptions) {
        this.send({ op: "subscribe", id: this.makeId("subscribe"), topic, type: sub.type });
      }
      this.listeners.open.forEach((cb) => cb());
    };
    this.socket.onclose = () => {
      // Offene Anfragen koennen nicht mehr beantwortet werden
      for (const handler of this.handlers.values()) handler({ op: "connection_lost" });
      this.handlers.clear();
      this.listeners.close.forEach((cb) => cb());
      setTimeout(() => this.connect(), this.reconnectDelayMs);
    };
    this.socket.onmessage = (event) => this.dispatch(JSON.parse(event.data));
  }

  dispatch(message) {
    switch (message.op) {
      case "publish": {
        const sub = this.subscriptions.get(message.topic);
        if (sub) sub.callbacks.forEach((cb) => cb(message.msg));
        break;
      }
      case "service_response":
      case "action_feedback":
      case "action_result": {
        const handler = this.handlers.get(message.id);
        if (handler) handler(message);
        break;
      }
      case "status":
        console.warn("rosbridge:", message.level, message.msg);
        break;
      default:
        break;
    }
  }

  makeId(prefix) {
    this.nextId += 1;
    return `${prefix}:${this.nextId}`;
  }

  send(message) {
    if (!this.connected) throw new Error("Keine Verbindung zu rosbridge");
    this.socket.send(JSON.stringify(message));
  }

  // Topic abonnieren. type z.B. "mini_farmbot_interfaces/msg/FarmbotState"
  subscribe(topic, type, callback) {
    let sub = this.subscriptions.get(topic);
    if (!sub) {
      sub = { type, callbacks: [] };
      this.subscriptions.set(topic, sub);
      if (this.connected) this.send({ op: "subscribe", id: this.makeId("subscribe"), topic, type });
    }
    sub.callbacks.push(callback);
  }

  // Service aufrufen. Liefert ein Promise mit der Antwort (values).
  callService(service, type, args = {}, timeoutMs = 10000) {
    return new Promise((resolve, reject) => {
      const id = this.makeId("call_service");
      const timer = setTimeout(() => {
        this.handlers.delete(id);
        reject(new Error(`Keine Antwort von ${service}`));
      }, timeoutMs);
      this.handlers.set(id, (message) => {
        clearTimeout(timer);
        this.handlers.delete(id);
        if (message.op === "connection_lost") reject(new Error("Verbindung getrennt"));
        else if (message.result) resolve(message.values);
        else reject(new Error(typeof message.values === "string" ? message.values : `${service} fehlgeschlagen`));
      });
      try {
        this.send({ op: "call_service", id, service, type, args });
      } catch (error) {
        clearTimeout(timer);
        this.handlers.delete(id);
        reject(error);
      }
    });
  }

  // ROS-2-Action-Ziel senden. Gibt die Ziel-ID zurueck (fuer cancelActionGoal).
  //   onFeedback(values)       waehrend der Ausfuehrung
  //   onResult(values)         Ziel erfolgreich (Status SUCCEEDED)
  //   onError(values, status)  abgebrochen, abgelehnt oder Verbindung getrennt
  sendActionGoal(action, actionType, args, { onFeedback, onResult, onError }) {
    const id = this.makeId("send_action_goal");
    this.handlers.set(id, (message) => {
      if (message.op === "action_feedback") {
        if (onFeedback) onFeedback(message.values);
        return;
      }
      this.handlers.delete(id);
      if (message.op === "connection_lost") {
        if (onError) onError("Verbindung getrennt", null);
      } else if (message.result && message.status === GOAL_STATUS_SUCCEEDED) {
        if (onResult) onResult(message.values);
      } else if (onError) {
        onError(message.values, message.status);
      }
    });
    try {
      this.send({ op: "send_action_goal", id, action, action_type: actionType, args, feedback: true });
    } catch (error) {
      this.handlers.delete(id);
      throw error;
    }
    return id;
  }

  cancelActionGoal(action, id) {
    this.send({ op: "cancel_action_goal", id, action });
  }
}
