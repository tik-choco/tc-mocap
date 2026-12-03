/** Count rendered text, ignoring closed disclosures, hidden nodes and camera names. */
export function visibleText(html, elements = new Map()) {
  const root = { tag: "root", attrs: "", children: [] }, stack = [root];
  for (const part of html.match(/<!--[\s\S]*?-->|<[^>]+>|[^<]+/g) ?? []) {
    if (part.startsWith("<!--") || part.startsWith("<!")) continue;
    if (part.startsWith("</")) { stack.pop(); continue; }
    if (!part.startsWith("<")) { stack.at(-1).children.push(part); continue; }
    const [, tag, attrs] = part.match(/^<([\w-]+)([\s\S]*?)>$/) ?? [];
    if (!tag) continue;
    const node = { tag, attrs, children: [] }; stack.at(-1).children.push(node);
    if (!["meta", "link", "input", "img", "br", "hr", "source", "wbr"].includes(tag)) stack.push(node);
  }
  function read(node) {
    if (typeof node === "string") return node;
    const id = node.attrs.match(/\bid="([^"]+)"/)?.[1], live = elements.get(id);
    if (["head", "script", "style"].includes(node.tag) || /\bclass="[^"]*(?:skip-link|sr-only)/.test(node.attrs)) return "";
    if (live ? live.hidden : /\shidden(?:\s|$)/.test(node.attrs)) return "";
    if (node.tag === "details" && !(live?.open ?? /\sopen(?:\s|$)/.test(node.attrs))) return node.children.filter(c => c.tag === "summary").map(read).join("");
    if (live?.children?.length) return (live.content ?? "") + live.children.map(readLive).join(" ");
    if (live?.content !== undefined) return live.textContent;
    return node.children.map(read).join(" ");
  }
  function readLive(node) {
    if (node.hidden || node.dataset.cameraName) return "";
    const children = node.tagName === "details" && !node.open ? node.children.filter(c => c.tagName === "summary") : node.children;
    return (node.content ?? "") + children.map(readLive).join(" ");
  }
  return read(root).replace(/&[^;]+;/g, "x").replace(/\s+/g, "");
}
