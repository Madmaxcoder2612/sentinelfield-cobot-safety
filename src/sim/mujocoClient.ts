import type { JointAngles, Vec3 } from './types';

export interface MujocoState {
  simTime: number;
  joints: JointAngles;
  jointVel: number[];
  torquesNm: number[];
  maxTorqueNm: number;
  contactForceN: number;
  tcpSpeedMps: number;
  tcpPos: Vec3;
  kineticEnergyJ: number;
  brakingActive: boolean;
}

export class MujocoBridgeClient {
  private ws: WebSocket | null = null;
  private url: string;
  private connected = false;
  private lastState: MujocoState | null = null;
  private awaitingReply = false;
  private pendingReset = false;
  private onStatusChange: (connected: boolean) => void;

  constructor(
    url = 'ws://127.0.0.1:8765',
    onStatusChange: (connected: boolean) => void = () => {}
  ) {
    this.url = url;
    this.onStatusChange = onStatusChange;
  }

  public connect() {
    if (this.ws) return;
    try {
      const ws = new WebSocket(this.url);
      this.ws = ws;

      ws.onopen = () => {
        this.connected = true;
        this.awaitingReply = false;
        this.onStatusChange(true);
      };

      ws.onmessage = (event) => {
        this.awaitingReply = false;
        try {
          const msg = JSON.parse(event.data);
          if (msg.type === 'mujoco_state') {
            this.lastState = msg as MujocoState;
          }
        } catch {
          // ignore malformed frame
        }
      };

      ws.onclose = () => {
        this.connected = false;
        this.awaitingReply = false;
        this.ws = null;
        this.onStatusChange(false);
      };

      ws.onerror = () => {
        ws.close();
      };
    } catch {
      this.connected = false;
      this.ws = null;
      this.onStatusChange(false);
    }
  }

  public disconnect() {
    if (this.ws) {
      this.ws.close();
      this.ws = null;
    }
    this.connected = false;
    this.awaitingReply = false;
    this.lastState = null;
  }

  public requestReset() {
    this.pendingReset = true;
  }

  public isConnected(): boolean {
    return this.connected;
  }

  public getLatestState(): MujocoState | null {
    return this.lastState;
  }

  public sendStep(
    targetJoints: JointAngles,
    humanHand: Vec3,
    payloadKg: number,
    carrying: boolean,
    stopMode: boolean
  ) {
    if (!this.ws || !this.connected || this.awaitingReply) return;
    this.awaitingReply = true;
    const reset = this.pendingReset;
    this.pendingReset = false;
    this.ws.send(
      JSON.stringify({
        reset,
        stopMode,
        targetJoints: {
          q0: targetJoints.q0,
          q1: targetJoints.q1,
          q2: targetJoints.q2,
          q3: targetJoints.q3,
          q4: targetJoints.q4,
          q5: targetJoints.q5,
        },
        humanHand,
        payloadKg,
        carrying,
        substeps: 4,
      })
    );
  }
}
