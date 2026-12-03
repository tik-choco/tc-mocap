import { create, fromBinary, toBinary } from '@bufbuild/protobuf';
import { EnvelopeSchema, type Envelope } from '../gen/mocap/v1/mocap_pb';

export const MAX_ENVELOPE_BYTES = 64 * 1024;

/** Versioned, bounded binary envelopes are the only post-auth wire format. */
export function envelope(body: Envelope['body']): Envelope { return create(EnvelopeSchema, { protocolVersion: 1, body }); }

/** Reject oversized output before handing it to a socket. */
export function encode(message: Envelope): Uint8Array<ArrayBuffer> {
  const bytes = toBinary(EnvelopeSchema, message);
  if (bytes.length > MAX_ENVELOPE_BYTES || message.protocolVersion !== 1) throw new Error('プロトコル上限または版が不正です。');
  return new Uint8Array(bytes);
}

/** Bound input before decoding and reject unsupported versions or missing bodies. */
export function decode(bytes: Uint8Array): Envelope {
  if (bytes.length > MAX_ENVELOPE_BYTES) throw new Error('メッセージが上限を超えました。');
  const message = fromBinary(EnvelopeSchema, bytes);
  if (message.protocolVersion !== 1 || message.body.case === undefined) throw new Error('プロトコル版または本文が不正です。');
  return message;
}
