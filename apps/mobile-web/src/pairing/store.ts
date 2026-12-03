/** Local structured-clone storage; private keys remain non-extractable. */
import type { ResumeRecord } from '../link';

export interface DeviceIdentity {
  keys: CryptoKeyPair;
  resume?: ResumeRecord;
}

async function database(): Promise<IDBDatabase> {
  return new Promise((resolve, reject) => {
    const request = indexedDB.open('tc-mocap-device', 1);
    request.onupgradeneeded = () => request.result.createObjectStore('identity');
    request.onsuccess = () => resolve(request.result);
    request.onerror = () => reject(new Error('端末鍵を保存できません。'));
  });
}

/** Read or atomically replace the device identity. Undefined forgets the key. */
export async function identityStore(operation: 'read' | 'write', value?: DeviceIdentity): Promise<DeviceIdentity | undefined> {
  const db = await database();
  return new Promise((resolve, reject) => {
    const transaction = db.transaction('identity', operation === 'read' ? 'readonly' : 'readwrite');
    const store = transaction.objectStore('identity');
    const request = operation === 'read' ? store.get('device') : value ? store.put(value, 'device') : store.delete('device');
    transaction.oncomplete = () => { db.close(); resolve(operation === 'read' ? request.result as DeviceIdentity | undefined : value); };
    transaction.onerror = transaction.onabort = () => { db.close(); reject(new Error('端末鍵を保存できません。')); };
  });
}
