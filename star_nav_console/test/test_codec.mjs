// The page's protobuf reader and writer (web/pbcodec.mjs) on the cases
// test_console.py gives it, which checks the answers against Python's
// protobuf:
//
//   in:  {schema, decode: [{type, hex}], encode: [{type, message}]}
//   out: {decoded: [message], encoded: [hex]}

import {readFileSync} from 'node:fs';

import {decode, encode} from '../web/pbcodec.mjs';

const {schema, decode: toDecode, encode: toEncode} = JSON.parse(readFileSync(0, 'utf8'));
const out = {
  decoded: toDecode.map((c) => decode(schema, c.type, Uint8Array.from(Buffer.from(c.hex, 'hex')))),
  encoded: toEncode.map((c) => Buffer.from(encode(schema, c.type, c.message)).toString('hex')),
};
// Bytes as a list of numbers
console.log(JSON.stringify(out, (key, value) =>
  value instanceof Uint8Array ? Array.from(value) : value));
