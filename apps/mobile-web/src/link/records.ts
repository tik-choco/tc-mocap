/** The data channel supplies confidentiality, integrity and delivery semantics. */
export type Delivery = 'reliable' | 'unreliable';
export const MAX_FRAME = 65_536;
export const MAX_PLAINTEXT = MAX_FRAME;

export function validateApplication(bytes: Uint8Array): void {
  // Protobuf tag zero is invalid and reserved for small link control frames.
  if (bytes.length === 0 || bytes.length > MAX_FRAME || bytes[0] === 0) throw new Error('protocol');
}

export function validateDelivery(delivery: Delivery): void {
  if (delivery !== 'reliable' && delivery !== 'unreliable') throw new Error('protocol');
}
