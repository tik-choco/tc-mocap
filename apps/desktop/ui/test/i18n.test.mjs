import test from "node:test";
import assert from "node:assert/strict";
import { copy } from "../copy.js";

const languages = ["ja", "en", "zh-CN"];

/** Flatten nested copy objects into dotted key paths, e.g. "cameraState.ok". */
function entries(value, prefix = "") {
  return Object.entries(value).flatMap(([key, item]) => {
    const path = prefix ? `${prefix}.${key}` : key;
    return item !== null && typeof item === "object" ? entries(item, path) : [[path, item]];
  });
}

test("UI copy exists for Japanese, English and Simplified Chinese", () => {
  assert.deepEqual(Object.keys(copy).sort(), [...languages].sort());
});

test("every language has the same copy keys, including nested ones", () => {
  const reference = entries(copy.ja).map(([key]) => key).sort();
  for (const language of languages.slice(1)) {
    const keys = entries(copy[language]).map(([key]) => key).sort();
    assert.deepEqual(
      { missing: reference.filter(key => !keys.includes(key)), extra: keys.filter(key => !reference.includes(key)) },
      { missing: [], extra: [] },
      `${language} copy keys differ from ja`,
    );
  }
});

test("no copy value is empty", () => {
  for (const language of languages) {
    for (const [key, value] of entries(copy[language])) {
      assert.equal(typeof value, "string", `${language}.${key} must be a string`);
      assert.ok(value.trim().length > 0, `${language}.${key} is empty`);
    }
  }
});
