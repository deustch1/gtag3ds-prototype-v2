// ============================================================================
//  Gilla 3DS game server  -  runs for free on Cloudflare Workers (+ one Durable Object)
//
//  It is a "relay + referee":
//    * every 3DS connects with a WebSocket to  wss://<your-worker>/ws
//    * each 3DS sends its own pose ~15x a second; the server bundles everybody's poses into
//      one snapshot and sends it back ~15x a second
//    * the server runs the round clock (lobby -> intermission -> round -> end), picks the
//      monster, and keeps track of who is alive
//    * rips and throws are small one-shot events that the monster's 3DS sends
//
//  Nothing runs while nobody is playing (a Durable Object sleeps and costs nothing).
//
//  Message layout (all binary).  POSE = 36 bytes, see main.c "ONLINE, part 2".
//    client -> server : 'P' POSE | 'R' victim | 'H' victim vx vy vz (i16 x100) | 'p' seqLo seqHi
//    server -> client : 'W' id proto | 'T' snapshot | 'R' victim by | 'H' victim vx vy vz | 'p' seq | 'F'
//    snapshot 'T'     : [0]'T' [1]phase [2,3]round [4]monster [5]flags(bit0 = monster won)
//                       [6,7]time left in 1/10 s [8]presentMask [9]aliveMask [10]seed [11]count
//                       then count x ( id, POSE[36] )
// ============================================================================

const MAX_PLAYERS = 6;
const POSE_LEN = 36;
const PROTO = 1;
const TICK_MS = 66;               // snapshot rate (~15 per second)
const MIN_PLAYERS = 2;
const INTERMISSION_MS = 8000;
const ROUND_MS = 75000;
const END_MS = 5000;
const SILENT_MS = 8000;           // a 3DS that sends nothing for this long is dropped

const WAIT = 0, INTER = 1, RUN = 2, END = 3;

export default {
  async fetch(request, env) {
    const url = new URL(request.url);
    if (url.pathname === "/ws") {
      if (request.headers.get("Upgrade") !== "websocket") {
        return new Response("This is the Gilla 3DS game server. Start the game on your 3DS and pick ONLINE.\n", { status: 426 });
      }
      // everybody shares ONE lobby
      const stub = env.ROOM.get(env.ROOM.idFromName("lobby"));
      return stub.fetch(request);
    }
    return new Response("Gilla 3DS game server is running.\n", { headers: { "content-type": "text/plain" } });
  },
};

function popcount(x) { let n = 0; while (x) { n += x & 1; x >>= 1; } return n; }

export class Room {
  constructor(state, env) {
    this.slots = new Array(MAX_PLAYERS).fill(null);   // { id, ws, pose, seen }
    this.timer = null;
    this.resetRound();
  }

  resetRound() {
    this.phase = WAIT;
    this.round = 0;
    this.monster = 255;
    this.alive = 0;
    this.present = 0;
    this.phaseEnd = 0;
    this.monsterWon = 0;
    this.seed = 0;
  }

  async fetch(request) {
    const pair = new WebSocketPair();
    const client = pair[0];
    const server = pair[1];
    server.accept();
    server.binaryType = "arraybuffer";

    const id = this.slots.findIndex((s) => s === null);
    if (id < 0) {
      try { server.send(new Uint8Array([0x46])); } catch (e) {}   // 'F' = full
      try { server.close(1013, "full"); } catch (e) {}
      return new Response(null, { status: 101, webSocket: client });
    }

    const p = { id, ws: server, pose: null, seen: Date.now() };
    this.slots[id] = p;
    this.present |= 1 << id;
    // joining the lobby / the intermission = you play this round; joining later = you watch
    if (this.phase === WAIT || this.phase === INTER) this.alive |= 1 << id;
    else this.alive &= ~(1 << id);

    server.addEventListener("message", (ev) => this.onMessage(p, ev.data));
    server.addEventListener("close", () => this.drop(p));
    server.addEventListener("error", () => this.drop(p));
    try { server.send(new Uint8Array([0x57, id, PROTO])); } catch (e) {}   // 'W' = welcome

    if (!this.timer) this.timer = setInterval(() => this.tick(), TICK_MS);
    return new Response(null, { status: 101, webSocket: client });
  }

  drop(p) {
    if (this.slots[p.id] !== p) return;
    this.slots[p.id] = null;
    this.present &= ~(1 << p.id);
    this.alive &= ~(1 << p.id);
    try { p.ws.close(1000, "bye"); } catch (e) {}
    if (this.present === 0) {                 // empty room: go back to sleep
      if (this.timer) { clearInterval(this.timer); this.timer = null; }
      this.resetRound();
    }
  }

  onMessage(p, data) {
    if (!(data instanceof ArrayBuffer)) return;
    const b = new Uint8Array(data);
    if (b.length < 1 || b.length > 64) return;
    p.seen = Date.now();
    switch (b[0]) {
      case 0x50:                                           // 'P' pose
        if (b.length === 1 + POSE_LEN) p.pose = b.slice(1);
        break;
      case 0x52:                                           // 'R' rip: only the monster, only during a round
        if (b.length >= 2) this.onRip(p, b[1]);
        break;
      case 0x48:                                           // 'H' throw: pass it on to the victim
        if (b.length === 8 && p.id === this.monster && this.phase === RUN) {
          const v = this.slots[b[1]];
          if (v && v !== p) { try { v.ws.send(b); } catch (e) {} }
        }
        break;
      case 0x70:                                           // 'p' ping: echo
        try { p.ws.send(b); } catch (e) {}
        break;
    }
  }

  onRip(p, victim) {
    if (p.id !== this.monster || this.phase !== RUN) return;
    if (victim >= MAX_PLAYERS || victim === p.id) return;
    if (!this.slots[victim] || !((this.alive >> victim) & 1)) return;
    this.alive &= ~(1 << victim);
    const msg = new Uint8Array([0x52, victim, p.id]);
    for (const s of this.slots) if (s && s !== p) { try { s.ws.send(msg); } catch (e) {} }
  }

  // ---- the round clock ------------------------------------------------------
  startRound(now) {
    const ids = [];
    for (let i = 0; i < MAX_PLAYERS; i++) if ((this.present >> i) & 1) ids.push(i);
    this.round = (this.round + 1) & 0xffff;
    this.monster = ids[Math.floor(Math.random() * ids.length)];
    this.alive = this.present;
    this.monsterWon = 0;
    this.seed = Math.floor(Math.random() * 256);
    this.phase = INTER;
    this.phaseEnd = now + INTERMISSION_MS;
  }

  toWait() {
    this.phase = WAIT;
    this.monster = 255;
    this.alive = this.present;
    this.phaseEnd = 0;
  }

  endRound(now, monsterWon) {
    this.phase = END;
    this.monsterWon = monsterWon ? 1 : 0;
    this.phaseEnd = now + END_MS;
  }

  stepRound(now) {
    const n = popcount(this.present);
    switch (this.phase) {
      case WAIT:
        this.alive = this.present;
        this.monster = 255;
        if (n >= MIN_PLAYERS) this.startRound(now);
        break;
      case INTER:
        if (n < MIN_PLAYERS) this.toWait();
        else if (!((this.present >> this.monster) & 1)) this.startRound(now);   // the monster left: draw again
        else if (now >= this.phaseEnd) { this.phase = RUN; this.phaseEnd = now + ROUND_MS; }
        break;
      case RUN: {
        if (n < MIN_PLAYERS) { this.toWait(); break; }
        if (!((this.present >> this.monster) & 1)) { this.endRound(now, false); break; }   // monster left: runners win
        const runners = this.alive & this.present & ~(1 << this.monster);
        if (runners === 0) this.endRound(now, true);
        else if (now >= this.phaseEnd) this.endRound(now, false);
        break;
      }
      case END:
        if (now >= this.phaseEnd) { if (n >= MIN_PLAYERS) this.startRound(now); else this.toWait(); }
        break;
    }
  }

  // ---- 15x a second ---------------------------------------------------------
  tick() {
    const now = Date.now();
    for (const s of this.slots) {
      if (s && now - s.seen > SILENT_MS) this.drop(s);          // a 3DS that went to sleep / lost wifi
    }
    if (this.present === 0) return;
    this.stepRound(now);

    let count = 0;
    for (const s of this.slots) if (s && s.pose) count++;
    const left = this.phase === WAIT ? 0 : Math.max(0, Math.min(65535, Math.ceil((this.phaseEnd - now) / 100)));
    const msg = new Uint8Array(12 + count * (1 + POSE_LEN));
    msg[0] = 0x54;                                // 'T'
    msg[1] = this.phase;
    msg[2] = this.round & 255;
    msg[3] = (this.round >> 8) & 255;
    msg[4] = this.monster;
    msg[5] = this.monsterWon & 1;
    msg[6] = left & 255;
    msg[7] = (left >> 8) & 255;
    msg[8] = this.present;
    msg[9] = this.alive;
    msg[10] = this.seed;
    msg[11] = count;
    let off = 12;
    for (const s of this.slots) {
      if (s && s.pose) { msg[off++] = s.id; msg.set(s.pose, off); off += POSE_LEN; }
    }
    for (const s of this.slots) if (s) { try { s.ws.send(msg); } catch (e) {} }
  }
      }
