// Reads and writes the protobuf messages of the console's interface.
//
// The messages are described by /schema.json, which the gateway writes from
// proto/console.proto when it starts (console_rpc.schema), so the page needs
// no generated code and no library. It knows the types that file uses and no
// more: double, float, uint32, bool, enum, string, bytes, messages and
// repeated fields of them. The gateway refuses to start with any other.
//
// A message is a plain object with the proto's field names. A field that was
// not sent has its default (0, false, '', [], an object of defaults); an enum
// is its name. No DOM here, so it also runs under Node (test/test_codec.mjs).

const VARINT = 0, FIXED64 = 1, BYTES = 2, FIXED32 = 5;
const WIRE = {double: FIXED64, float: FIXED32, uint32: VARINT, bool: VARINT, enum: VARINT,
              string: BYTES, bytes: BYTES, message: BYTES};

const utf8 = new TextEncoder();
const text = new TextDecoder();

// -- writing ------------------------------------------------------------------

function pushVarint(out, value) {
  // Not with bit operators: they stop at 32 bits
  while (value > 127) {
    out.push((value % 128) | 0x80);
    value = Math.floor(value / 128);
  }
  out.push(value);
}

function pushFloat(out, value, bytes) {
  const view = new DataView(new ArrayBuffer(bytes));
  if (bytes === 8) view.setFloat64(0, value, true); else view.setFloat32(0, value, true);
  for (let i = 0; i < bytes; i++) out.push(view.getUint8(i));
}

function pushBytes(out, bytes) {
  pushVarint(out, bytes.length);
  for (const b of bytes) out.push(b);
}

function pushValue(schema, out, field, value) {
  switch (field.type) {
    case 'double': pushFloat(out, value, 8); break;
    case 'float': pushFloat(out, value, 4); break;
    case 'uint32': pushVarint(out, value); break;
    case 'bool': out.push(value ? 1 : 0); break;
    case 'enum': pushVarint(out, enumNumber(schema, field.of, value)); break;
    case 'string': pushBytes(out, utf8.encode(value)); break;
    case 'bytes': pushBytes(out, value); break;
    case 'message': pushBytes(out, write(schema, field.of, value)); break;
  }
}

function enumNumber(schema, name, value) {
  if (typeof value === 'number') return value;
  for (const [number, label] of Object.entries(schema.enums[name])) {
    if (label === value) return Number(number);
  }
  throw new Error(`${name} has no value ${value}`);
}

function isDefault(field, value) {
  if (value === undefined || value === null) return true;
  switch (field.type) {
    case 'message': return false;
    case 'string': return value === '';
    case 'bytes': return value.length === 0;
    case 'bool': return value === false;
    case 'enum': return value === 0;
    default: return value === 0;
  }
}

function write(schema, type, message) {
  const out = [];
  for (const field of schema.messages[type]) {
    const value = message[field.name];
    const wire = WIRE[field.type];
    if (!field.repeated) {
      // proto3: a field at its default is not sent (an enum by its name is)
      if (isDefault(field, value)) continue;
      pushVarint(out, field.number * 8 + wire);
      pushValue(schema, out, field, value);
    } else if (value && value.length) {
      if (wire === BYTES) {
        for (const item of value) {
          pushVarint(out, field.number * 8 + BYTES);
          pushValue(schema, out, field, item);
        }
      } else {
        // Numbers of a repeated field go packed into one
        const packed = [];
        for (const item of value) pushValue(schema, packed, field, item);
        pushVarint(out, field.number * 8 + BYTES);
        pushBytes(out, packed);
      }
    }
  }
  return out;
}

export function encode(schema, type, message) {
  return Uint8Array.from(write(schema, type, message || {}));
}

// -- reading ------------------------------------------------------------------

class Reader {
  constructor(bytes) {
    this.bytes = bytes;
    this.view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    this.at = 0;
  }

  varint() {
    let value = 0, scale = 1;
    for (;;) {
      if (this.at >= this.bytes.length) throw new Error('message cut short');
      const b = this.bytes[this.at++];
      value += (b & 0x7f) * scale;
      if (!(b & 0x80)) return value;
      scale *= 128;
    }
  }

  take(length) {
    if (this.at + length > this.bytes.length) throw new Error('message cut short');
    this.at += length;
    return this.bytes.subarray(this.at - length, this.at);
  }

  skip(wire) {
    if (wire === VARINT) this.varint();
    else if (wire === FIXED64) this.take(8);
    else if (wire === FIXED32) this.take(4);
    else if (wire === BYTES) this.take(this.varint());
    else throw new Error(`wire type ${wire}`);
  }

  value(schema, field) {
    switch (field.type) {
      case 'double': this.take(8); return this.view.getFloat64(this.at - 8, true);
      case 'float': this.take(4); return this.view.getFloat32(this.at - 4, true);
      case 'uint32': return this.varint();
      case 'bool': return this.varint() !== 0;
      case 'enum': {
        const number = this.varint();
        return schema.enums[field.of][number] ?? number;
      }
      case 'string': return text.decode(this.take(this.varint()));
      case 'bytes': return this.take(this.varint()).slice();
      case 'message': return read(schema, field.of, this.take(this.varint()));
    }
    throw new Error(`type ${field.type}`);
  }
}

// A message with every field at its default.
export function blank(schema, type) {
  const message = {};
  for (const field of schema.messages[type]) {
    if (field.repeated) message[field.name] = [];
    else if (field.type === 'message') message[field.name] = blank(schema, field.of);
    else if (field.type === 'string') message[field.name] = '';
    else if (field.type === 'bytes') message[field.name] = new Uint8Array(0);
    else if (field.type === 'bool') message[field.name] = false;
    else if (field.type === 'enum') message[field.name] = schema.enums[field.of][0] ?? 0;
    else message[field.name] = 0;
  }
  return message;
}

function read(schema, type, bytes) {
  const fields = new Map(schema.messages[type].map((f) => [f.number, f]));
  const message = blank(schema, type);
  const reader = new Reader(bytes);
  while (reader.at < bytes.length) {
    const tag = reader.varint();
    const wire = tag % 8, field = fields.get(Math.floor(tag / 8));
    if (!field) {
      reader.skip(wire);  // a field of a newer interface
    } else if (!field.repeated) {
      message[field.name] = reader.value(schema, field);
    } else if (wire === BYTES && WIRE[field.type] !== BYTES) {
      const packed = new Reader(reader.take(reader.varint()));
      while (packed.at < packed.bytes.length) {
        message[field.name].push(packed.value(schema, field));
      }
    } else {
      message[field.name].push(reader.value(schema, field));
    }
  }
  return message;
}

export function decode(schema, type, bytes) {
  return read(schema, type, bytes);
}
