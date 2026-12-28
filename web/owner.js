// The owner key. It is private: it stays in this browser, which makes from it the public key
// that goes on a board, and the signature on each command. The board's side is src/owner_command.h.
const LETTERS = '0123456789abcdefghjkmnpqrstvwxyz';   // no i, l, o or u: easy to copy by hand

export const newOwnerKey = () => [...crypto.getRandomValues(new Uint8Array(32))]
  .map((byte) => LETTERS[byte & 31]).join('').match(/.{4}/g).join('-');

export const tidyKey = (key) => key.toLowerCase().replace(/[\s-]/g, '');

// The MAC a board reports in its messages, from the ID in its name (the same bytes, reversed).
export function topicMac(id) {
  if (!/^([0-9a-f]{12}|[0-9a-f]{16})$/.test(id)) return null;
  let bytes = id.match(/../g).reverse();
  if (bytes.length === 8 && bytes[3] === 'ff' && bytes[4] === 'fe') bytes = [...bytes.slice(0, 3), ...bytes.slice(5)];
  return bytes.length === 6 ? bytes.join('') : null;
}

// How a board is listed: the type and the end of its MAC address tell apart two with the same name.
export function boardLabel({ name, board, topic }) {
  const mac = topicMac(topic.split('_').pop());
  return [name, board, mac && `ID …${mac.slice(-4)}`].filter(Boolean).join(' · ');
}

const hex = (bytes) => [...new Uint8Array(bytes)].map((byte) => byte.toString(16).padStart(2, '0')).join('');
const text = (value) => new TextEncoder().encode(value);

// The Ed25519 key pair made from an owner key.
async function pair(typed) {
  const key = tidyKey(typed);
  if (key.length !== 32 || [...key].some((letter) => !LETTERS.includes(letter))) {
    throw new Error('that is not a whole owner key: copy all eight groups of four');
  }
  const seed = new Uint8Array(await crypto.subtle.digest('SHA-256', text(`wesense-owner-key\n${key}`)));
  // The fixed PKCS #8 wrapping of an Ed25519 private key.
  const wrapped = new Uint8Array([...[0x30, 0x2e, 2, 1, 0, 0x30, 5, 6, 3, 0x2b, 0x65, 0x70, 4, 0x22, 4, 0x20], ...seed]);
  const secret = await crypto.subtle.importKey('pkcs8', wrapped, { name: 'Ed25519' }, true, ['sign']);
  const { x } = await crypto.subtle.exportKey('jwk', secret);
  return { secret, public: hex(Uint8Array.from(atob(x.replace(/-/g, '+').replace(/_/g, '/')), (c) => c.charCodeAt(0))) };
}

export const publicKey = async (typed) => (await pair(typed)).public;

// A key as the browser can keep it: it signs, but its private half cannot be read back out.
export async function ownerKey(typed) {
  const { secret, public: pub } = await pair(typed);
  const pkcs8 = await crypto.subtle.exportKey('pkcs8', secret);
  return { public: pub, secret: await crypto.subtle.importKey('pkcs8', pkcs8, { name: 'Ed25519' }, false, ['sign']) };
}

// One command for one board, ready to publish to <board topic>/signed. `key` is as typed, or from ownerKey().
export async function signCommand(key, mac, path, value = '', counter = Date.now()) {
  const body = `${counter} ${path} ${value}`;
  const signature = await crypto.subtle.sign('Ed25519', (typeof key === 'string' ? await pair(key) : key).secret, text(`wesense-command\n${mac}\n${body}`));
  return `${hex(signature)} ${body}`;
}
