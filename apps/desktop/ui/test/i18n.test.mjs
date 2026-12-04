import test from "node:test";
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { copy } from "../copy.js";

const languages = ["ja", "en", "zh-CN"];

test("each static aria-label has a translation in every setup language", async () => {
  const html = await readFile(new URL("../index.html", import.meta.url), "utf8");
  const labels = [...html.matchAll(/<[a-z][^<>]*\saria-label="([^"]+)"[^<>]*>/g)];
  assert.ok(labels.length > 0);
  for (const [tag, fallback] of labels) {
    const key = tag.match(/\sdata-aria-label="([^"]+)"/)?.[1];
    assert.ok(key, `Missing copy key for ${fallback}`);
    assert.equal(copy.ja[key], fallback);
    for (const language of languages) {
      assert.ok(Object.hasOwn(copy[language], key), `Missing ${language} translation for ${key}`);
    }
  }
});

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
