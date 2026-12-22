const http = require('http');
const fs = require('fs');
const path = require('path');
const crypto = require('crypto');

const PORT = Number(process.env.PORT) || 3333;
const DEFAULT_CHANNEL = 'frixen1';
const PUBLIC_DIR = path.join(__dirname, 'public');
const ASSETS_DIR = path.join(PUBLIC_DIR, 'assets');
const DATA_DIR = path.join(__dirname, 'data');
const WINNERS_FILE = path.join(DATA_DIR, 'winners.json');
const STICKMAN_WINNERS_FILE = path.join(DATA_DIR, 'stickman-winners.json');
const OVERLAY_CONFIG_FILE = path.join(DATA_DIR, 'overlay-config.json');
const ROUND_DURATION_MS = 20 * 60 * 1000;
fs.mkdirSync(DATA_DIR, { recursive: true });

const DEFAULT_ELEMENTS = {
  banner: {
    scale: 1.3,
    width: 0,
    height: 0,
    minWidth: 180,
    maxWidth: 620,
    paddingX: 14,
    paddingY: 7,
    borderRadius: 10,
    x: 26,
    y: 22,
    mainTextSize: 14,
    secondaryTextSize: 13,
    fontWeight: 700,
    letterSpacing: 1.5,
    textAlign: 'left',
    bgColor: '#0e1626',
    textColor: '#f8fafc',
    secondaryTextColor: '#bae6fd',
    borderColor: '#7dd3fc',
    borderWidth: 1,
    shadowIntensity: 65,
    bgOpacity: 100,
    glowIntensity: 20,
  },
  winner: {
    scale: 1.3,
    width: 210,
    height: 0,
    minWidth: 186,
    maxWidth: 540,
    paddingX: 18,
    paddingY: 10,
    borderRadius: 10,
    x: 26,
    y: 22,
    mainTextSize: 30,
    secondaryTextSize: 13,
    fontWeight: 700,
    letterSpacing: 1.0,
    textAlign: 'center',
    bgColor: '#0e1626',
    textColor: '#f8fafc',
    secondaryTextColor: '#7dd3fc',
    borderColor: '#7dd3fc',
    borderWidth: 1,
    shadowIntensity: 65,
    bgOpacity: 100,
    glowIntensity: 25,
  },
};

function clampNum(v, lo, hi, fallback) {
  const n = Number(v);
  if (!Number.isFinite(n)) return fallback;
  return n < lo ? lo : (n > hi ? hi : n);
}

function sanitizeElementConfig(raw, base) {
  if (!raw || typeof raw !== 'object') return { ...base };
  const hex = (v, fb) => (typeof v === 'string' && /^#[0-9a-fA-F]{6}$/.test(v) ? v : fb);
  return {
    scale: clampNum(raw.scale, 0.5, 2.2, base.scale),
    width: clampNum(raw.width, 0, 900, base.width),
    height: clampNum(raw.height, 0, 400, base.height),
    minWidth: clampNum(raw.minWidth, 80, 700, base.minWidth),
    maxWidth: clampNum(raw.maxWidth, 150, 1000, base.maxWidth),
    paddingX: clampNum(raw.paddingX, 0, 60, base.paddingX),
    paddingY: clampNum(raw.paddingY, 0, 50, base.paddingY),
    borderRadius: clampNum(raw.borderRadius, 0, 40, base.borderRadius),
    x: clampNum(raw.x, 0, 1600, base.x),
    y: clampNum(raw.y, 0, 950, base.y),
    mainTextSize: clampNum(raw.mainTextSize, 10, 64, base.mainTextSize),
    secondaryTextSize: clampNum(raw.secondaryTextSize, 8, 40, base.secondaryTextSize),
    fontWeight: clampNum(raw.fontWeight, 400, 900, base.fontWeight),
    letterSpacing: clampNum(raw.letterSpacing, 0, 10, base.letterSpacing),
    textAlign: ['left', 'center', 'right'].includes(raw.textAlign) ? raw.textAlign : base.textAlign,
    bgColor: hex(raw.bgColor, base.bgColor),
    textColor: hex(raw.textColor, base.textColor),
    secondaryTextColor: hex(raw.secondaryTextColor, base.secondaryTextColor),
    borderColor: hex(raw.borderColor, base.borderColor),
    borderWidth: clampNum(raw.borderWidth, 0, 8, base.borderWidth),
    shadowIntensity: clampNum(raw.shadowIntensity, 0, 100, base.shadowIntensity),
    bgOpacity: clampNum(raw.bgOpacity, 10, 100, base.bgOpacity),
    glowIntensity: clampNum(raw.glowIntensity, 0, 100, base.glowIntensity),
  };
}

function loadOverlayConfig(defaults) {
  try {
    if (fs.existsSync(OVERLAY_CONFIG_FILE)) {
      const saved = JSON.parse(fs.readFileSync(OVERLAY_CONFIG_FILE, 'utf8'));
      if (saved && typeof saved === 'object') {
        const merged = { ...defaults, ...saved };
        merged.elements = {
          banner: sanitizeElementConfig(saved.elements?.banner, DEFAULT_ELEMENTS.banner),
          winner: sanitizeElementConfig(saved.elements?.winner, DEFAULT_ELEMENTS.winner),
        };
        return merged;
      }
    }
  } catch {}
  return {
    ...defaults,
    elements: {
      banner: { ...DEFAULT_ELEMENTS.banner },
      winner: { ...DEFAULT_ELEMENTS.winner },
    },
  };
}

function saveOverlayConfig(cfg) {
  try {
    fs.writeFileSync(OVERLAY_CONFIG_FILE, JSON.stringify(cfg, null, 2), 'utf8');
  } catch {}
}

function loadJsonArray(file) {
  try {
    if (fs.existsSync(file)) {
      const parsed = JSON.parse(fs.readFileSync(file, 'utf8'));
      if (Array.isArray(parsed)) return parsed;
    }
  } catch {}
  return [];
}

function saveJsonArray(file, list) {
  try {
    fs.writeFileSync(file, JSON.stringify(list, null, 2), 'utf8');
  } catch {}
}

function loadWinnersHistory() { return loadJsonArray(WINNERS_FILE); }
function saveWinnersHistory(list) { saveJsonArray(WINNERS_FILE, list); }
const DASHBOARD_PASS = process.env.DASHBOARD_PASS || 'KickFrixenKey99@';
const OVERLAY_KEY = process.env.OVERLAY_KEY || '';
const SESSION_SECRET = process.env.SESSION_SECRET || crypto.createHash('sha256').update(DASHBOARD_PASS + ':kick-overlay').digest('hex');

const state = {
  channel: {
    slug: DEFAULT_CHANNEL,
    channelId: null,
    broadcasterUserId: null,
    chatroomId: null,
    username: DEFAULT_CHANNEL,
    connected: false,
    lastError: null,
    messageCount: 0,
    isLive: false,
    viewerCount: 0,
  },
  bot: {
    clientId: process.env.KICK_CLIENT_ID || '',
    clientSecret: process.env.KICK_CLIENT_SECRET || '',
    messageType: 'bot',
    accessToken: '',
    refreshToken: '',
    tokenExpiresAt: 0,
    announceStart: true,
    announceClose: false,
    announceWinner: true,
    announceTimerEnd: false,
    startTemplate: '🎉 GIVEAWAY OPEN: {prize}! Type {keyword} in chat to enter!',
    winnerTemplate: '🏆 CONGRATS @{winner}! You won {prize}!',
    timerEndTemplate: '⏰ Time is up!',
  },
  overlay: loadOverlayConfig({
    showTimer: true,
    showGiveaway: true,
    showRecentWinners: true,
    accentColor: '#38bdf8',
    theme: 'ice',
    promoText: 'CODE: FRIX10',
    timerAutoOpenGiveaway: true,
    autoAnnounceStart: true,
    autoAnnounceWinner: true,
    autoAnnounceTimer: true,
    annStartTag: 'GIVEAWAY LIVE',
    annStartTitle: '{prize}',
    annStartMsg: 'Type {keyword} in Kick chat to enter',
    annWinTag: 'GIVEAWAY WINNER',
    annWinTitle: '{winner}',
    annWinMsg: 'Won {prize}',
    annTimerTag: 'ENTER NOW',
    annTimerTitle: 'TYPE {keyword} IN CHAT',
    annTimerMsg: 'Entries are now open!',
  }),
  timer: {
    mode: 'countdown',
    label: 'GIVEAWAY TIMER',
    durationMs: ROUND_DURATION_MS,
    accumulatedMs: 0,
    startedAt: null,
    running: false,
  },
  giveaway: {
    status: 'idle',
    prize: '$5 Giveaway',
    keyword: '!enter',
    subOnly: false,
    excludeWinners: true,
    entrants: [],
    winner: null,
    winnersHistory: loadWinnersHistory(),
    rollSequence: [],
  },
  stickman: {
    status: 'idle', // 'idle' | 'open' | 'fighting' | 'winner'
    prize: '$5 Stickman 1v1',
    keyword: '!fight',
    entrants: [],
    fighter1: null,
    fighter2: null,
    winner: null,
    fightScript: null,
    winnersHistory: loadJsonArray(STICKMAN_WINNERS_FILE),
  },
  chatHistory: [],
};

const seenMessageIds = new Set();
const seenOrder = [];
const sseClients = new Set();
let pollTimer = null;
let rollTimeout = null;
let stickmanTimeout = null;
let initialSeedDone = false;
let pendingOAuth = null;

function rememberMessageId(id) {
  if (seenMessageIds.has(id)) return false;
  seenMessageIds.add(id);
  seenOrder.push(id);
  if (seenOrder.length > 600) {
    seenMessageIds.delete(seenOrder.shift());
  }
  return true;
}

function handleTimerEnded() {
  const g = state.giveaway;
  const kw = !g.keyword || g.keyword === '*' ? 'anything' : g.keyword;
  if (state.overlay.autoAnnounceTimer) {
    const vars = { prize: g.prize, keyword: kw, winner: '', count: g.entrants.length };
    broadcast('announce', {
      id: crypto.randomUUID(),
      tag: formatBotTemplate(state.overlay.annTimerTag, vars),
      title: 'TIME IS UP',
      message: `${state.timer.label || 'Timer'} finished`,
      style: 'cyan',
      durationMs: 6000,
    });
  }
}

function getTimerSnapshot() {
  const t = state.timer;
  let elapsed = t.accumulatedMs;
  if (t.running && t.startedAt) elapsed += Date.now() - t.startedAt;
  const displayMs = t.mode === 'countdown' ? Math.max(0, t.durationMs - elapsed) : elapsed;
  if (t.mode === 'countdown' && t.running && displayMs === 0) {
    t.accumulatedMs = t.durationMs;
    t.startedAt = null;
    t.running = false;
    handleTimerEnded();
  }
  return { ...t, displayMs, serverNow: Date.now() };
}

function getPublicState() {
  return {
    channel: state.channel,
    overlay: state.overlay,
    timer: getTimerSnapshot(),
    giveaway: state.giveaway,
    stickman: state.stickman,
    chatHistory: state.chatHistory.slice(-50),
  };
}

function broadcast(event, data) {
  const payload = `event: ${event}\ndata: ${JSON.stringify(data)}\n\n`;
  for (const res of sseClients) {
    try {
      res.write(payload);
    } catch {
      sseClients.delete(res);
    }
  }
}

function broadcastState() {
  broadcast('state', getPublicState());
}

function getRedirectUri(req) {
  const proto = (req.headers['x-forwarded-proto'] || 'http').split(',')[0].trim();
  const host = req.headers['x-forwarded-host'] || req.headers.host || `localhost:${PORT}`;
  return `${proto}://${host}/auth/kick/callback`;
}

async function refreshBotTokenIfNeeded() {
  if (!state.bot.accessToken && state.bot.clientId && state.bot.clientSecret && state.bot.messageType === 'bot') {
    const body = new URLSearchParams({
      grant_type: 'client_credentials',
      client_id: state.bot.clientId,
      client_secret: state.bot.clientSecret,
    });
    const res = await fetch('https://id.kick.com/oauth/token', {
      method: 'POST',
      headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
      body,
    });
    if (res.ok) {
      const tok = await res.json();
      state.bot.accessToken = tok.access_token;
      state.bot.tokenExpiresAt = Date.now() + (tok.expires_in || 3600) * 1000;
      return state.bot.accessToken;
    }
  }
  if (state.bot.refreshToken && state.bot.tokenExpiresAt && Date.now() > state.bot.tokenExpiresAt - 60000) {
    const body = new URLSearchParams({
      grant_type: 'refresh_token',
      client_id: state.bot.clientId,
      client_secret: state.bot.clientSecret,
      refresh_token: state.bot.refreshToken,
    });
    const res = await fetch('https://id.kick.com/oauth/token', {
      method: 'POST',
      headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
      body,
    });
    if (res.ok) {
      const tok = await res.json();
      state.bot.accessToken = tok.access_token;
      if (tok.refresh_token) state.bot.refreshToken = tok.refresh_token;
      state.bot.tokenExpiresAt = Date.now() + (tok.expires_in || 3600) * 1000;
    }
  }
  return state.bot.accessToken;
}

async function sendBotMessage(content) {
  const text = String(content || '').trim();
  if (!text) throw new Error('Message is empty');
  const token = await refreshBotTokenIfNeeded();
  if (!token) throw new Error('Bot not connected yet.');
  const payload = {
    content: text.slice(0, 500),
    type: state.bot.messageType === 'user' ? 'user' : 'bot',
  };
  if (payload.type === 'user') {
    const uid = state.channel.broadcasterUserId || (state.channel.slug === 'frixen1' ? 29176855 : null);
    if (uid) payload.broadcaster_user_id = Number(uid);
  }
  const res = await fetch('https://api.kick.com/public/v1/chat', {
    method: 'POST',
    headers: { Authorization: `Bearer ${token}`, 'Content-Type': 'application/json', Accept: 'application/json' },
    body: JSON.stringify(payload),
  });
  const respText = await res.text();
  if (!res.ok) throw new Error(`Kick Chat API ${res.status}: ${respText.slice(0, 200)}`);
  return respText ? JSON.parse(respText) : { ok: true };
}

function formatBotTemplate(tpl, vars) {
  return String(tpl || '')
    .replace(/\{prize\}/g, vars.prize ?? '')
    .replace(/\{keyword\}/g, vars.keyword ?? '')
    .replace(/\{winner\}/g, vars.winner ?? '')
    .replace(/\{count\}/g, String(vars.count ?? 0));
}

const KICK_HEADERS = {
  'User-Agent': 'Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/131.0.0.0 Safari/537.36',
  Accept: 'application/json',
};

async function resolveChannel(slug) {
  const cleanSlug = String(slug || DEFAULT_CHANNEL).trim().toLowerCase();
  state.channel.slug = cleanSlug;
  state.channel.connected = false;
  state.channel.lastError = null;
  initialSeedDone = false;
  seenMessageIds.clear();
  seenOrder.length = 0;
  state.chatHistory = [];

  try {
    const res = await fetch(`https://kick.com/api/v2/channels/${encodeURIComponent(cleanSlug)}`, {
      headers: KICK_HEADERS,
    });
    if (!res.ok) throw new Error(`Kick API returned HTTP ${res.status}`);
    const data = await res.json();
    state.channel.channelId = data.id;
    state.channel.broadcasterUserId = data.user_id || data.user?.id || null;
    state.channel.chatroomId = data.chatroom?.id || null;
    state.channel.username = data.user?.username || cleanSlug;
    state.channel.isLive = Boolean(data.livestream);
    state.channel.viewerCount = data.livestream?.viewer_count || 0;
    state.channel.connected = true;
    state.channel.lastError = null;
    broadcastState();
    await pollKickMessages();
  } catch (err) {
    state.channel.connected = false;
    state.channel.lastError = err.message;
    broadcastState();
  }
}

function hasSubscriberBadge(badges) {
  if (!Array.isArray(badges)) return false;
  return badges.some((b) => ['subscriber', 'founder', 'broadcaster'].includes(b.type));
}

function processIncomingMessage(rawMsg, allowGiveawayEntry) {
  if (!rawMsg || !rawMsg.id) return;
  if (!rememberMessageId(rawMsg.id)) return;

  const msg = {
    id: rawMsg.id,
    content: String(rawMsg.content || ''),
    type: rawMsg.type || 'message',
    createdAt: rawMsg.created_at || new Date().toISOString(),
    sender: {
      id: rawMsg.sender?.id || 0,
      username: rawMsg.sender?.username || 'Unknown',
      slug: rawMsg.sender?.slug || '',
      color: rawMsg.sender?.identity?.color || '#53FC18',
      badges: Array.isArray(rawMsg.sender?.identity?.badges) ? rawMsg.sender.identity.badges : [],
    },
  };

  state.chatHistory.push(msg);
  if (state.chatHistory.length > 100) state.chatHistory.shift();
  state.channel.messageCount += 1;
  broadcast('chat', msg);

  if (allowGiveawayEntry && state.giveaway.status === 'open') {
    tryEnterGiveaway(msg);
  }
  if (allowGiveawayEntry && state.stickman.status === 'open') {
    tryEnterStickman(msg);
  }
}

function tryEnterStickman(msg) {
  const s = state.stickman;
  const kw = (s.keyword || '').trim().toLowerCase();
  const text = msg.content.trim().toLowerCase();
  if (kw && kw !== '*') {
    const tokens = text.split(/\s+/);
    if (!tokens.includes(kw) && !text.startsWith(kw)) return false;
  }
  const unameLower = msg.sender.username.toLowerCase();
  if (s.entrants.some((e) => e.username.toLowerCase() === unameLower)) return false;
  s.entrants.push({
    username: msg.sender.username,
    color: msg.sender.color,
    enteredAt: new Date().toISOString(),
  });
  broadcast('stickman', s);
  return true;
}

function generateFightScript(winnerSide) {
  const seed = crypto.randomInt(1, 2147483647);
  const introMs = 2400;
  const durationMs = introMs + crypto.randomInt(11200, 14200);
  return {
    id: crypto.randomUUID(),
    winnerSide,
    seed,
    introMs,
    durationMs,
  };
}

function tryEnterGiveaway(msg) {
  const g = state.giveaway;
  const kw = (g.keyword || '').trim().toLowerCase();
  const text = msg.content.trim().toLowerCase();

  if (kw && kw !== '*') {
    const tokens = text.split(/\s+/);
    const matchesToken = tokens.includes(kw);
    const matchesStart = text.startsWith(kw);
    if (!matchesToken && !matchesStart) return false;
  }
  if (g.subOnly && !hasSubscriberBadge(msg.sender.badges)) return false;

  const unameLower = msg.sender.username.toLowerCase();
  if (g.excludeWinners && g.winnersHistory.some((w) => w.username.toLowerCase() === unameLower)) return false;
  if (g.entrants.some((e) => e.username.toLowerCase() === unameLower)) return false;

  g.entrants.push({
    username: msg.sender.username,
    color: msg.sender.color,
    badges: msg.sender.badges,
    enteredAt: new Date().toISOString(),
  });
  broadcast('giveaway', g);
  return true;
}

async function pollKickMessages() {
  if (!state.channel.channelId) return;
  try {
    const res = await fetch(`https://kick.com/api/v2/channels/${state.channel.channelId}/messages`, {
      headers: KICK_HEADERS,
    });
    if (!res.ok) throw new Error(`Messages API HTTP ${res.status}`);
    const json = await res.json();
    const list = json?.data?.messages;
    if (Array.isArray(list)) {
      const sorted = [...list].sort((a, b) => new Date(a.created_at) - new Date(b.created_at));
      if (!initialSeedDone) {
        const recent = sorted.slice(-15);
        for (const m of sorted) {
          if (recent.includes(m)) processIncomingMessage(m, false);
          else rememberMessageId(m.id);
        }
        initialSeedDone = true;
        broadcastState();
      } else {
        for (const m of sorted) processIncomingMessage(m, true);
      }
    }
    if (!state.channel.connected) {
      state.channel.connected = true;
      state.channel.lastError = null;
      broadcastState();
    }
  } catch (err) {
    state.channel.lastError = err.message;
  }
}

function startPolling() {
  if (pollTimer) clearInterval(pollTimer);
  pollTimer = setInterval(pollKickMessages, 1300);
  setInterval(() => {
    if (state.timer.running && state.timer.mode === 'countdown') {
      const snap = getTimerSnapshot();
      if (!snap.running) broadcast('timer', snap);
    }
  }, 400);
}

function readBody(req) {
  return new Promise((resolve, reject) => {
    let body = '';
    req.on('data', (chunk) => {
      body += chunk;
      if (body.length > 1e6) req.destroy();
    });
    req.on('end', () => {
      if (!body) return resolve({});
      try {
        resolve(JSON.parse(body));
      } catch {
        reject(new Error('Invalid JSON'));
      }
    });
    req.on('error', reject);
  });
}

function sendJson(res, status, data) {
  res.writeHead(status, { 'Content-Type': 'application/json', 'Cache-Control': 'no-store' });
  res.end(JSON.stringify(data));
}

function parseCookies(req) {
  const header = req.headers.cookie || '';
  const out = {};
  for (const part of header.split(';')) {
    const idx = part.indexOf('=');
    if (idx > 0) out[part.slice(0, idx).trim()] = decodeURIComponent(part.slice(idx + 1).trim());
  }
  return out;
}

function makeSessionToken() {
  const exp = Date.now() + 30 * 24 * 60 * 60 * 1000;
  const sig = crypto.createHmac('sha256', SESSION_SECRET).update(String(exp)).digest('hex');
  return `${exp}.${sig}`;
}

function isAuthed(req) {
  const tok = parseCookies(req).kick_dash;
  if (!tok) return false;
  const [expStr, sig] = tok.split('.');
  if (!expStr || !sig || Date.now() > Number(expStr)) return false;
  const expected = crypto.createHmac('sha256', SESSION_SECRET).update(expStr).digest('hex');
  try {
    return crypto.timingSafeEqual(Buffer.from(sig), Buffer.from(expected));
  } catch {
    return false;
  }
}

function isOverlayAllowed(req, url) {
  if (!OVERLAY_KEY) return true;
  if (isAuthed(req)) return true;
  return url.searchParams.get('key') === OVERLAY_KEY;
}

function serveStatic(res, filePath, contentType) {
  fs.readFile(filePath, (err, content) => {
    if (err) {
      res.writeHead(404);
      res.end('Not found');
      return;
    }
    res.writeHead(200, { 'Content-Type': contentType, 'Cache-Control': 'no-store' });
    res.end(content);
  });
}

const server = http.createServer(async (req, res) => {
  const url = new URL(req.url, `http://localhost:${PORT}`);
  const pathname = url.pathname;

  if (pathname === '/health' && req.method === 'GET') {
    return sendJson(res, 200, { ok: true });
  }

  if (pathname === '/api/login' && req.method === 'POST') {
    try {
      const body = await readBody(req);
      if (String(body.password || '') !== DASHBOARD_PASS) {
        return sendJson(res, 401, { error: 'Wrong access code' });
      }
      const token = makeSessionToken();
      res.writeHead(200, {
        'Content-Type': 'application/json',
        'Set-Cookie': `kick_dash=${encodeURIComponent(token)}; HttpOnly; Path=/; SameSite=Lax; Max-Age=2592000`,
      });
      return res.end(JSON.stringify({ ok: true }));
    } catch (e) {
      return sendJson(res, 400, { error: e.message });
    }
  }

  if (pathname === '/api/logout' && req.method === 'POST') {
    res.writeHead(200, {
      'Content-Type': 'application/json',
      'Set-Cookie': 'kick_dash=; HttpOnly; Path=/; SameSite=Lax; Max-Age=0',
    });
    return res.end(JSON.stringify({ ok: true }));
  }

  if (pathname === '/api/auth-status' && req.method === 'GET') {
    return sendJson(res, 200, { authed: isAuthed(req), overlayLocked: Boolean(OVERLAY_KEY) });
  }

  if (pathname === '/events' && req.method === 'GET') {
    if (!isOverlayAllowed(req, url)) {
      res.writeHead(401);
      return res.end('Unauthorized');
    }
    res.writeHead(200, {
      'Content-Type': 'text/event-stream',
      'Cache-Control': 'no-cache',
      Connection: 'keep-alive',
    });
    res.write(`event: state\ndata: ${JSON.stringify(getPublicState())}\n\n`);
    sseClients.add(res);
    const keepAlive = setInterval(() => {
      try { res.write(': ping\n\n'); } catch { clearInterval(keepAlive); }
    }, 15000);
    req.on('close', () => { clearInterval(keepAlive); sseClients.delete(res); });
    return;
  }

  if (pathname === '/auth/kick/start' && req.method === 'GET') {
    if (!isAuthed(req)) {
      res.writeHead(401);
      return res.end('Unauthorized');
    }
    if (!state.bot.clientId) {
      res.writeHead(400, { 'Content-Type': 'text/plain' });
      return res.end('Please save your Kick App Client ID on /bot first.');
    }
    const verifier = crypto.randomBytes(32).toString('base64url');
    const challenge = crypto.createHash('sha256').update(verifier).digest('base64url');
    const oauthState = crypto.randomBytes(16).toString('hex');
    const redirectUri = getRedirectUri(req);
    pendingOAuth = { verifier, state: oauthState, redirectUri };

    const authUrl = new URL('https://id.kick.com/oauth/authorize');
    authUrl.searchParams.set('response_type', 'code');
    authUrl.searchParams.set('client_id', state.bot.clientId);
    authUrl.searchParams.set('redirect_uri', redirectUri);
    authUrl.searchParams.set('scope', 'chat:write user:read');
    authUrl.searchParams.set('code_challenge', challenge);
    authUrl.searchParams.set('code_challenge_method', 'S256');
    authUrl.searchParams.set('state', oauthState);

    res.writeHead(302, { Location: authUrl.toString() });
    return res.end();
  }

  if (pathname === '/auth/kick/callback' && req.method === 'GET') {
    const code = url.searchParams.get('code');
    const returnedState = url.searchParams.get('state');
    if (!code || !pendingOAuth || returnedState !== pendingOAuth.state) {
      res.writeHead(400, { 'Content-Type': 'text/html' });
      return res.end('<h2>OAuth failed or expired. Go back to /bot and try again.</h2>');
    }
    try {
      const body = new URLSearchParams({
        grant_type: 'authorization_code',
        client_id: state.bot.clientId,
        client_secret: state.bot.clientSecret,
        redirect_uri: pendingOAuth.redirectUri,
        code_verifier: pendingOAuth.verifier,
        code,
      });
      const tokRes = await fetch('https://id.kick.com/oauth/token', {
        method: 'POST',
        headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
        body,
      });
      const tok = await tokRes.json();
      if (!tokRes.ok || !tok.access_token) throw new Error(JSON.stringify(tok));
      state.bot.accessToken = tok.access_token;
      state.bot.refreshToken = tok.refresh_token || '';
      state.bot.tokenExpiresAt = Date.now() + (tok.expires_in || 3600) * 1000;
      pendingOAuth = null;
      res.writeHead(302, { Location: '/bot?connected=1' });
      return res.end();
    } catch (e) {
      res.writeHead(500, { 'Content-Type': 'text/html' });
      return res.end(`<h2>Token exchange failed:</h2><pre>${e.message}</pre>`);
    }
  }

  // Protect all dashboard /api/* routes except login/logout/auth-status
  if (pathname.startsWith('/api/') && !isAuthed(req)) {
    return sendJson(res, 401, { error: 'Unauthorized — please log in' });
  }

  if (pathname === '/api/bot/config' && req.method === 'GET') {
    return sendJson(res, 200, {
      clientId: state.bot.clientId,
      redirectUri: getRedirectUri(req),
      messageType: state.bot.messageType,
      connected: Boolean(state.bot.accessToken),
      announceStart: state.bot.announceStart,
      announceClose: state.bot.announceClose,
      announceWinner: state.bot.announceWinner,
      announceTimerEnd: state.bot.announceTimerEnd,
      startTemplate: state.bot.startTemplate,
      winnerTemplate: state.bot.winnerTemplate,
      timerEndTemplate: state.bot.timerEndTemplate,
    });
  }

  if (pathname === '/api/bot/config' && req.method === 'POST') {
    try {
      const body = await readBody(req);
      Object.assign(state.bot, {
        ...(typeof body.clientId === 'string' ? { clientId: body.clientId.trim() } : {}),
        ...(typeof body.clientSecret === 'string' && body.clientSecret.trim() ? { clientSecret: body.clientSecret.trim() } : {}),
        ...(body.messageType === 'bot' || body.messageType === 'user' ? { messageType: body.messageType } : {}),
        ...(typeof body.announceStart === 'boolean' ? { announceStart: body.announceStart } : {}),
        ...(typeof body.announceClose === 'boolean' ? { announceClose: body.announceClose } : {}),
        ...(typeof body.announceWinner === 'boolean' ? { announceWinner: body.announceWinner } : {}),
        ...(typeof body.announceTimerEnd === 'boolean' ? { announceTimerEnd: body.announceTimerEnd } : {}),
        ...(typeof body.startTemplate === 'string' ? { startTemplate: body.startTemplate } : {}),
        ...(typeof body.winnerTemplate === 'string' ? { winnerTemplate: body.winnerTemplate } : {}),
        ...(typeof body.timerEndTemplate === 'string' ? { timerEndTemplate: body.timerEndTemplate } : {}),
      });
      if (body.disconnect) {
        state.bot.accessToken = '';
        state.bot.refreshToken = '';
        state.bot.tokenExpiresAt = 0;
      }
      return sendJson(res, 200, { ok: true });
    } catch (e) {
      return sendJson(res, 400, { error: e.message });
    }
  }

  if (pathname === '/api/bot/send' && req.method === 'POST') {
    try {
      const body = await readBody(req);
      const result = await sendBotMessage(body.content);
      return sendJson(res, 200, { ok: true, result });
    } catch (e) {
      return sendJson(res, 400, { error: e.message });
    }
  }

  if (pathname === '/api/state' && req.method === 'GET') {
    return sendJson(res, 200, getPublicState());
  }

  if (pathname === '/api/channel' && req.method === 'POST') {
    try {
      const body = await readBody(req);
      await resolveChannel(body.slug || DEFAULT_CHANNEL);
      return sendJson(res, 200, { ok: true, channel: state.channel });
    } catch (e) {
      return sendJson(res, 400, { error: e.message });
    }
  }

  if (pathname === '/api/announce' && req.method === 'POST') {
    try {
      const body = await readBody(req);
      if (body.clear) {
        broadcast('announce', { clear: true });
        return sendJson(res, 200, { ok: true });
      }
      broadcast('announce', {
        id: crypto.randomUUID(),
        tag: String(body.tag || 'ANNOUNCEMENT').slice(0, 24),
        title: String(body.title || 'STREAM UPDATE').slice(0, 60),
        message: String(body.message || '').slice(0, 140),
        style: ['cyan', 'gold', 'alert', 'kick'].includes(body.style) ? body.style : 'cyan',
        durationMs: Math.max(2000, Math.min(30000, Number(body.durationSeconds || 7) * 1000)),
      });
      return sendJson(res, 200, { ok: true });
    } catch (e) {
      return sendJson(res, 400, { error: e.message });
    }
  }

  if (pathname === '/api/overlay' && req.method === 'GET') {
    return sendJson(res, 200, { ok: true, overlay: state.overlay, defaults: DEFAULT_ELEMENTS });
  }

  if (pathname === '/api/overlay' && req.method === 'POST') {
    try {
      const body = await readBody(req);
      Object.assign(state.overlay, {
        ...(typeof body.showTimer === 'boolean' ? { showTimer: body.showTimer } : {}),
        ...(typeof body.showGiveaway === 'boolean' ? { showGiveaway: body.showGiveaway } : {}),
        ...(typeof body.showRecentWinners === 'boolean' ? { showRecentWinners: body.showRecentWinners } : {}),
        ...(typeof body.timerAutoOpenGiveaway === 'boolean' ? { timerAutoOpenGiveaway: body.timerAutoOpenGiveaway } : {}),
        ...(typeof body.autoAnnounceStart === 'boolean' ? { autoAnnounceStart: body.autoAnnounceStart } : {}),
        ...(typeof body.autoAnnounceWinner === 'boolean' ? { autoAnnounceWinner: body.autoAnnounceWinner } : {}),
        ...(typeof body.autoAnnounceTimer === 'boolean' ? { autoAnnounceTimer: body.autoAnnounceTimer } : {}),
        ...(typeof body.accentColor === 'string' && /^#[0-9a-fA-F]{6}$/.test(body.accentColor) ? { accentColor: body.accentColor } : {}),
        ...(['ice', 'gold', 'kick', 'violet'].includes(body.theme) ? { theme: body.theme } : {}),
        ...(typeof body.promoText === 'string' ? { promoText: body.promoText.slice(0, 60) } : {}),
        ...(typeof body.annStartTag === 'string' ? { annStartTag: body.annStartTag.slice(0, 30) } : {}),
        ...(typeof body.annStartTitle === 'string' ? { annStartTitle: body.annStartTitle.slice(0, 60) } : {}),
        ...(typeof body.annStartMsg === 'string' ? { annStartMsg: body.annStartMsg.slice(0, 140) } : {}),
        ...(typeof body.annWinTag === 'string' ? { annWinTag: body.annWinTag.slice(0, 30) } : {}),
        ...(typeof body.annWinTitle === 'string' ? { annWinTitle: body.annWinTitle.slice(0, 60) } : {}),
        ...(typeof body.annWinMsg === 'string' ? { annWinMsg: body.annWinMsg.slice(0, 140) } : {}),
        ...(typeof body.annTimerTag === 'string' ? { annTimerTag: body.annTimerTag.slice(0, 30) } : {}),
        ...(typeof body.annTimerTitle === 'string' ? { annTimerTitle: body.annTimerTitle.slice(0, 60) } : {}),
        ...(typeof body.annTimerMsg === 'string' ? { annTimerMsg: body.annTimerMsg.slice(0, 140) } : {}),
      });
      if (!state.overlay.elements) {
        state.overlay.elements = {
          banner: { ...DEFAULT_ELEMENTS.banner },
          winner: { ...DEFAULT_ELEMENTS.winner },
        };
      }
      if (body.elements && typeof body.elements === 'object') {
        if (body.elements.banner) {
          state.overlay.elements.banner = sanitizeElementConfig(
            { ...state.overlay.elements.banner, ...body.elements.banner },
            DEFAULT_ELEMENTS.banner
          );
        }
        if (body.elements.winner) {
          state.overlay.elements.winner = sanitizeElementConfig(
            { ...state.overlay.elements.winner, ...body.elements.winner },
            DEFAULT_ELEMENTS.winner
          );
        }
      }
      if (body.resetElement === 'banner' || body.resetElement === 'winner') {
        state.overlay.elements[body.resetElement] = { ...DEFAULT_ELEMENTS[body.resetElement] };
      }
      saveOverlayConfig(state.overlay);
      broadcastState();
      return sendJson(res, 200, { ok: true, overlay: state.overlay });
    } catch (e) {
      return sendJson(res, 400, { error: e.message });
    }
  }

  if (pathname === '/api/timer' && req.method === 'POST') {
    try {
      const body = await readBody(req);
      const t = state.timer;

      if (typeof body.label === 'string') t.label = body.label.slice(0, 40);
      if (body.mode === 'countdown' || body.mode === 'countup') t.mode = body.mode;

      if (Number.isFinite(body.durationSeconds)) {
        t.durationMs = Math.max(1000, body.durationSeconds * 1000);
        t.accumulatedMs = 0;
        t.startedAt = t.running ? Date.now() : null;
      }

      if (Number.isFinite(body.addSeconds)) {
        if (t.mode === 'countdown') t.durationMs = Math.max(1000, t.durationMs + body.addSeconds * 1000);
        else t.accumulatedMs = Math.max(0, t.accumulatedMs + body.addSeconds * 1000);
      }

      if (body.action === 'start') {
        if (!t.running) {
          if (t.mode === 'countdown' && t.accumulatedMs >= t.durationMs) t.accumulatedMs = 0;
          t.startedAt = Date.now();
          t.running = true;
        }
      } else if (body.action === 'pause') {
        if (t.running && t.startedAt) {
          t.accumulatedMs += Date.now() - t.startedAt;
          t.startedAt = null;
          t.running = false;
        }
      } else if (body.action === 'reset') {
        t.accumulatedMs = 0;
        t.startedAt = null;
        t.running = false;
      }

      broadcast('timer', getTimerSnapshot());
      return sendJson(res, 200, { ok: true, timer: getTimerSnapshot() });
    } catch (e) {
      return sendJson(res, 400, { error: e.message });
    }
  }

  if (pathname === '/api/stickman' && req.method === 'POST') {
    try {
      const body = await readBody(req);
      const s = state.stickman;

      if (typeof body.prize === 'string') s.prize = body.prize.trim() || '$5 Stickman 1v1';
      if (typeof body.keyword === 'string') s.keyword = body.keyword.trim() || '!fight';

      if (body.action === 'start') {
        if (stickmanTimeout) clearTimeout(stickmanTimeout);
        s.status = 'open';
        s.fighter1 = null;
        s.fighter2 = null;
        s.winner = null;
        s.fightScript = null;
        if (body.clearEntrants !== false) s.entrants = [];
      } else if (body.action === 'simulate_entries') {
        const names = ['ShadowFist', 'IceBlade', 'Vortex', 'Kuro', 'Frosty', 'Apex', 'Zenith', 'Striker'];
        for (const n of names) {
          if (!s.entrants.some((e) => e.username.toLowerCase() === n.toLowerCase())) {
            s.entrants.push({ username: n, color: '#7dd3fc', enteredAt: new Date().toISOString() });
          }
        }
        if (s.status === 'idle') s.status = 'open';
      } else if (body.action === 'add_entrant' && body.username) {
        const uname = String(body.username).trim();
        if (uname && !s.entrants.some((e) => e.username.toLowerCase() === uname.toLowerCase())) {
          s.entrants.push({ username: uname, color: '#7dd3fc', enteredAt: new Date().toISOString() });
        }
      } else if (body.action === 'remove_entrant' && body.username) {
        const target = String(body.username).toLowerCase();
        s.entrants = s.entrants.filter((e) => e.username.toLowerCase() !== target);
      } else if (body.action === 'clear') {
        if (stickmanTimeout) clearTimeout(stickmanTimeout);
        s.status = 'idle';
        s.entrants = [];
        s.fighter1 = null;
        s.fighter2 = null;
        s.winner = null;
        s.fightScript = null;
      } else if (body.action === 'clear_history') {
        s.winnersHistory = [];
        saveJsonArray(STICKMAN_WINNERS_FILE, s.winnersHistory);
      } else if (body.action === 'fight') {
        if (s.entrants.length < 2) {
          return sendJson(res, 400, { error: 'Need at least 2 fighters to start a 1v1!' });
        }
        if (stickmanTimeout) clearTimeout(stickmanTimeout);

        const pool = [...s.entrants];
        for (let i = pool.length - 1; i > 0; i--) {
          const j = crypto.randomInt(0, i + 1);
          [pool[i], pool[j]] = [pool[j], pool[i]];
        }
        s.fighter1 = pool[0];
        s.fighter2 = pool[1];
        const winnerSide = crypto.randomInt(0, 2) === 0 ? 1 : 2;
        const chosenWinner = winnerSide === 1 ? s.fighter1 : s.fighter2;
        s.winner = chosenWinner;
        s.fightScript = generateFightScript(winnerSide);
        s.status = 'fighting';
        broadcast('stickman', s);

        stickmanTimeout = setTimeout(() => {
          s.status = 'winner';
          const winEntry = {
            username: chosenWinner.username,
            opponent: (winnerSide === 1 ? s.fighter2 : s.fighter1).username,
            prize: s.prize,
            wonAt: new Date().toISOString(),
          };
          s.winnersHistory.unshift(winEntry);
          if (s.winnersHistory.length > 50) s.winnersHistory.pop();
          saveJsonArray(STICKMAN_WINNERS_FILE, s.winnersHistory);

          state.giveaway.winnersHistory.unshift({
            username: chosenWinner.username,
            prize: s.prize,
            wonAt: winEntry.wonAt,
          });
          if (state.giveaway.winnersHistory.length > 50) state.giveaway.winnersHistory.pop();
          saveWinnersHistory(state.giveaway.winnersHistory);

          broadcast('stickman', s);
          broadcast('giveaway', state.giveaway);
        }, s.fightScript.durationMs);

        return sendJson(res, 200, { ok: true, stickman: s });
      }

      broadcast('stickman', s);
      return sendJson(res, 200, { ok: true, stickman: s });
    } catch (e) {
      return sendJson(res, 400, { error: e.message });
    }
  }

  if (pathname === '/api/giveaway' && req.method === 'POST') {
    try {
      const body = await readBody(req);
      const g = state.giveaway;

      if (typeof body.prize === 'string') g.prize = body.prize.trim() || 'Giveaway';
      if (typeof body.keyword === 'string') g.keyword = body.keyword.trim();
      if (typeof body.subOnly === 'boolean') g.subOnly = body.subOnly;
      if (typeof body.excludeWinners === 'boolean') g.excludeWinners = body.excludeWinners;

      if (body.action === 'start') {
        if (rollTimeout) clearTimeout(rollTimeout);
        g.status = 'open';
        g.winner = null;
        g.rollSequence = [];
        if (body.clearEntrants !== false) g.entrants = [];
        if (state.overlay.autoAnnounceStart) {
          const kw = !g.keyword || g.keyword === '*' ? 'anything' : g.keyword;
          const vars = { prize: g.prize, keyword: kw, winner: '', count: 0 };
          broadcast('announce', {
            id: crypto.randomUUID(),
            tag: formatBotTemplate(state.overlay.annStartTag, vars),
            title: formatBotTemplate(state.overlay.annStartTitle, vars),
            message: formatBotTemplate(state.overlay.annStartMsg, vars),
            style: 'cyan',
            durationMs: 7000,
          });
        }
      } else if (body.action === 'close') {
        if (g.status === 'open') g.status = 'closed';
      } else if (body.action === 'clear') {
        if (rollTimeout) clearTimeout(rollTimeout);
        g.entrants = [];
        g.winner = null;
        g.rollSequence = [];
        g.status = 'idle';
      } else if (body.action === 'clear_history') {
        g.winnersHistory = [];
        saveWinnersHistory(g.winnersHistory);
      } else if (body.action === 'remove_entrant' && body.username) {
        const target = String(body.username).toLowerCase();
        g.entrants = g.entrants.filter((e) => e.username.toLowerCase() !== target);
      } else if (body.action === 'add_entrant' && body.username) {
        const uname = String(body.username).trim();
        if (uname && !g.entrants.some((e) => e.username.toLowerCase() === uname.toLowerCase())) {
          g.entrants.push({ username: uname, color: '#53FC18', badges: [], enteredAt: new Date().toISOString() });
        }
      } else if (body.action === 'roll') {
        const pool = g.excludeWinners
          ? g.entrants.filter((e) => !g.winnersHistory.some((w) => w.username.toLowerCase() === e.username.toLowerCase()))
          : g.entrants;
        if (pool.length === 0) return sendJson(res, 400, { error: 'No eligible entrants to roll from.' });

        if (rollTimeout) clearTimeout(rollTimeout);
        // Cryptographically uniform Fisher-Yates shuffle so every entrant has an equal, unpredictable chance
        const shuffled = [...pool];
        for (let i = shuffled.length - 1; i > 0; i--) {
          const j = crypto.randomInt(0, i + 1);
          [shuffled[i], shuffled[j]] = [shuffled[j], shuffled[i]];
        }
        const chosen = shuffled[crypto.randomInt(0, shuffled.length)];
        const steps = crypto.randomInt(28, 39);
        const seq = [];
        for (let i = 0; i < steps; i++) {
          let pick = shuffled[crypto.randomInt(0, shuffled.length)].username;
          if (shuffled.length > 1 && seq.length > 0 && pick === seq[seq.length - 1]) {
            pick = shuffled[(shuffled.findIndex((x) => x.username === pick) + 1) % shuffled.length].username;
          }
          seq.push(pick);
        }
        seq.push(chosen.username);

        g.status = 'rolling';
        g.winner = chosen;
        g.rollSequence = seq;
        broadcast('giveaway', g);

        rollTimeout = setTimeout(() => {
          g.status = 'winner';
          g.winnersHistory.unshift({ username: chosen.username, prize: g.prize, wonAt: new Date().toISOString() });
          if (g.winnersHistory.length > 50) g.winnersHistory.pop();
          saveWinnersHistory(g.winnersHistory);
          broadcast('giveaway', g);
        }, 4000);

        return sendJson(res, 200, { ok: true, giveaway: g });
      }

      broadcast('giveaway', g);
      return sendJson(res, 200, { ok: true, giveaway: g });
    } catch (e) {
      return sendJson(res, 400, { error: e.message });
    }
  }

  if (pathname === '/api/test-chat' && req.method === 'POST') {
    try {
      const body = await readBody(req);
      const fakeMsg = {
        id: 'test-' + crypto.randomUUID(),
        content: body.content || (state.giveaway.status === 'open' ? state.giveaway.keyword || 'LFG!' : 'Yo Frixen! Great stream!'),
        type: 'message',
        created_at: new Date().toISOString(),
        sender: {
          id: 999999,
          username: body.username || 'Viewer_' + crypto.randomInt(100, 999),
          slug: 'test',
          identity: {
            color: body.color || ['#53FC18', '#38BDF8', '#F472B6', '#FACC15', '#A78BFA'][crypto.randomInt(0, 5)],
            badges: body.sub ? [{ type: 'subscriber', text: 'Subscriber' }] : [],
          },
        },
      };
      processIncomingMessage(fakeMsg, true);
      return sendJson(res, 200, { ok: true });
    } catch (e) {
      return sendJson(res, 400, { error: e.message });
    }
  }

const LOGIN_HTML = `<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>Locked</title>
  <style>
    * { box-sizing: border-box; }
    body { margin: 0; height: 100vh; display: grid; place-items: center; background: #070b14; color: #f0f9ff; font-family: Inter, system-ui, sans-serif; }
    .box { width: 340px; background: #0f1624; border: 1px solid #233047; border-radius: 14px; padding: 24px; display: flex; flex-direction: column; gap: 14px; box-shadow: 0 20px 50px rgba(0,0,0,0.65); }
    .head { display: flex; align-items: center; gap: 10px; }
    .logo { width: 34px; height: 34px; border-radius: 8px; background: #38bdf8; color: #050a14; font-weight: 900; display: grid; place-items: center; font-size: 18px; }
    input, button { font: inherit; border-radius: 8px; padding: 10px 12px; outline: none; }
    input { background: #162033; border: 1px solid #233047; color: #f0f9ff; }
    input:focus { border-color: #38bdf8; }
    button { background: #38bdf8; color: #050a14; border: none; font-weight: 700; cursor: pointer; }
    button:hover { background: #7dd3fc; }
    .err { color: #fca5a5; font-size: 12px; display: none; }
  </style>
</head>
<body>
  <div class="box">
    <div class="head">
      <div class="logo">K</div>
      <div>
        <div style="font-weight:800;font-size:16px;">Private Access</div>
        <div style="color:#8b95a5;font-size:12px;">Enter your access code</div>
      </div>
    </div>
    <input id="pw" type="password" placeholder="Access code..." autofocus onkeydown="if(event.key==='Enter')login()" />
    <div class="err" id="err">Wrong access code</div>
    <button onclick="login()">Unlock</button>
  </div>
  <script>
    async function login() {
      const password = document.getElementById('pw').value;
      const r = await fetch('/api/login', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ password }) });
      if (!r.ok) { document.getElementById('err').style.display = 'block'; return; }
      location.reload();
    }
  </script>
</body>
</html>`;

  if (pathname.startsWith('/assets/')) {
    const rel = pathname.slice('/assets/'.length).replace(/\.\./g, '');
    const ext = path.extname(rel).toLowerCase();
    const mime = ext === '.png' ? 'image/png' : ext === '.jpg' || ext === '.jpeg' ? 'image/jpeg' : ext === '.webp' ? 'image/webp' : ext === '.svg' ? 'image/svg+xml' : ext === '.mp3' ? 'audio/mpeg' : 'application/octet-stream';
    return serveStatic(res, path.join(ASSETS_DIR, rel), mime);
  }
  if (pathname === '/bot') {
    if (!isAuthed(req)) {
      res.writeHead(200, { 'Content-Type': 'text/html; charset=utf-8', 'Cache-Control': 'no-store' });
      return res.end(LOGIN_HTML);
    }
    return serveStatic(res, path.join(PUBLIC_DIR, 'bot.html'), 'text/html; charset=utf-8');
  }
  if (pathname === '/stickman-engine.js') {
    return serveStatic(res, path.join(PUBLIC_DIR, 'stickman-engine.js'), 'application/javascript; charset=utf-8');
  }
  if (pathname === '/stickman') {
    if (!isAuthed(req)) {
      res.writeHead(200, { 'Content-Type': 'text/html; charset=utf-8', 'Cache-Control': 'no-store' });
      return res.end(LOGIN_HTML);
    }
    return serveStatic(res, path.join(PUBLIC_DIR, 'stickman.html'), 'text/html; charset=utf-8');
  }
  if (pathname === '/' || pathname === '/dashboard') {
    if (!isAuthed(req)) {
      res.writeHead(200, { 'Content-Type': 'text/html; charset=utf-8', 'Cache-Control': 'no-store' });
      return res.end(LOGIN_HTML);
    }
    return serveStatic(res, path.join(PUBLIC_DIR, 'dashboard.html'), 'text/html; charset=utf-8');
  }
  if (pathname === '/overlay') {
    if (!isOverlayAllowed(req, url)) {
      res.writeHead(401, { 'Content-Type': 'text/plain' });
      return res.end('Unauthorized overlay key');
    }
    return serveStatic(res, path.join(PUBLIC_DIR, 'overlay.html'), 'text/html; charset=utf-8');
  }

  res.writeHead(404);
  res.end('Not Found');
});

server.listen(PORT, () => {
  console.log(`Kick Stream Overlay & Dashboard running at:`);
  console.log(`  Dashboard: http://localhost:${PORT}/`);
  console.log(`  Overlay:   http://localhost:${PORT}/overlay`);
  resolveChannel(DEFAULT_CHANNEL);
  startPolling();
});
