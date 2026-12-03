import { expect, it } from 'vitest';
import { copy, detectLanguage } from './copy';

it('provides every message in Japanese, English and Simplified Chinese', () => {
  for (const [key, message] of Object.entries(copy)) {
    expect(Object.keys(message).sort(), key).toEqual(['en', 'ja', 'zh-CN']);
    for (const value of Object.values(message)) expect(value.trim(), key).not.toBe('');
  }
});

it('picks the first supported browser language and falls back to Japanese', () => {
  expect(detectLanguage(['en-US'])).toBe('en');
  expect(detectLanguage(['zh-CN'])).toBe('zh-CN');
  expect(detectLanguage(['fr-FR', 'zh-Hans', 'en-US'])).toBe('zh-CN');
  expect(detectLanguage(['ja-JP', 'en-US'])).toBe('ja');
  expect(detectLanguage(['fr-FR'])).toBe('ja');
  expect(detectLanguage()).toBe('ja');
});
