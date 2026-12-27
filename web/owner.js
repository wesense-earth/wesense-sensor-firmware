// Owner logins. One secret key stays with the person; each board gets a login made from it,
// so the key is never stored on a board. The server side is claims.py in the deploy repo.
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

async function hmacHex(key, text) {
  const encoder = new TextEncoder();
  const secret = await crypto.subtle.importKey('raw', encoder.encode(key), { name: 'HMAC', hash: 'SHA-256' }, false, ['sign']);
  const signature = await crypto.subtle.sign('HMAC', secret, encoder.encode(text));
  return [...new Uint8Array(signature)].map((byte) => byte.toString(16).padStart(2, '0')).join('');
}

export async function boardLogin(typed, id) {
  const key = tidyKey(typed);
  if (key.length < 32 || [...key].some((letter) => !LETTERS.includes(letter))) {
    throw new Error('that is not a whole owner key: copy all eight groups of four');
  }
  const mac = topicMac(id);
  if (!mac) throw new Error('the board did not report its ID: update its firmware first');
  return {
    mqtt_user: `own-${(await hmacHex(key, 'owner-id')).slice(0, 16)}-${mac}`,
    mqtt_password: await hmacHex(key, `board:${mac}`),
  };
}

// A board's own login works for that board only, so it is left out of what is kept for other boards.
export function portable(values) {
  if (!values.mqtt_user?.startsWith('own-')) return values;
  const { mqtt_user, mqtt_password, ...rest } = values;
  return rest;
}
