// DOM 헬퍼 - 프레임워크 없이 화면을 조립하기 위한 최소 도구.
// h("div.card", {onclick}, ...children) 형태로 쓴다.

const SVG_NS = 'http://www.w3.org/2000/svg';
const SVG_TAGS = new Set(['svg', 'g', 'path', 'rect', 'circle', 'line', 'text', 'polyline', 'polygon']);

export function h(spec, props = null, ...children) {
  const [tag, ...classes] = String(spec).split('.');
  // SVG는 createElement로 만들면 렌더링되지 않는다 (HTMLUnknownElement가 된다)
  const isSvg = SVG_TAGS.has(tag);
  const node = isSvg
    ? document.createElementNS(SVG_NS, tag)
    : document.createElement(tag || 'div');
  if (classes.length) {
    if (isSvg) node.setAttribute('class', classes.join(' '));
    else node.className = classes.join(' ');
  }

  if (props && (props.nodeType || Array.isArray(props) || typeof props === 'string')) {
    children.unshift(props);
    props = null;
  }

  for (const [key, value] of Object.entries(props || {})) {
    if (value === null || value === undefined || value === false) continue;
    if (key === 'class') node.className = [node.className, value].filter(Boolean).join(' ');
    else if (key === 'style' && typeof value === 'object') Object.assign(node.style, value);
    else if (key === 'dataset') Object.assign(node.dataset, value);
    else if (key.startsWith('on') && typeof value === 'function') {
      node.addEventListener(key.slice(2).toLowerCase(), value);
    } else if (key === 'html') node.innerHTML = value;
    // SVG 속성(viewBox 등)은 프로퍼티가 읽기 전용이라 항상 setAttribute를 써야 한다
    else if (!isSvg && key in node && key !== 'list') node[key] = value;
    else node.setAttribute(key, value === true ? '' : value);
  }

  append(node, children);
  return node;
}

export function append(parent, children) {
  for (const child of children.flat(Infinity)) {
    if (child === null || child === undefined || child === false) continue;
    parent.appendChild(child.nodeType ? child : document.createTextNode(String(child)));
  }
  return parent;
}

export function clear(node) {
  while (node.firstChild) node.removeChild(node.firstChild);
  return node;
}

export function card(title, opts = {}, ...children) {
  const head = title || opts.note || opts.actions
    ? h('div.card-head',
        title ? h('h3.card-title', title) : null,
        opts.note ? h('span.card-note', opts.note) : null,
        h('span.spacer'),
        opts.actions || null)
    : null;
  return h('section.card' + (opts.class ? '.' + opts.class : ''), head, ...children);
}

export function badge(text, kind = '') {
  return h('span.badge' + (kind ? '.' + kind : ''), text);
}

export function field(label, control) {
  return h('div.field', h('label', label), control);
}

export function stat(label, value) {
  return h('div.stat', h('div.stat-label', label), h('div.stat-value', value));
}

/**
 * Ditto 대기 애니메이션.
 *
 * 누끼를 따서 인코딩한 투명 WebM을 우선 표시하고, 비디오를 재생하지
 * 못하는 브라우저에서만 기존 CSS 블롭을 fallback으로 남긴다.
 *
 * @param {string} label 애니메이션 아래에 붙일 문구 (없으면 생략)
 * @param {string} hint  보조 문구 (예상 소요 등)
 */
export function blob(label = '', hint = '') {
  const visual = h('div.blob',
    h('i.blob-body'),
    h('i.blob-body.is-echo'),
    h('span.blob-face', h('i.blob-eye'), h('i.blob-eye')),
    h('video.blob-video', {
      src: '/assets/ditto.webm',
      autoplay: true,
      loop: true,
      muted: true,
      playsInline: true,
      preload: 'auto',
      ariaLabel: 'Ditto 대기 애니메이션',
      oncanplay: (event) => {
        const video = event.currentTarget;
        video.parentElement?.classList.add('is-video-ready');
        if (window.matchMedia?.('(prefers-reduced-motion: reduce)').matches) video.pause();
      },
    }));

  return h('div.blob-wrap',
    visual,
    label ? h('div.blob-label', label) : null,
    hint ? h('div.blob-hint', hint) : null);
}

export function kv(pairs) {
  const dl = h('dl.kv');
  for (const [key, value] of pairs) {
    dl.appendChild(h('dt', key));
    dl.appendChild(h('dd', value === null || value === undefined || value === '' ? '—' : String(value)));
  }
  return dl;
}

// --- 포맷 ---
export const fmt = {
  num(value, digits = 3) {
    if (value === null || value === undefined || Number.isNaN(Number(value))) return '—';
    return Number(value).toFixed(digits);
  },
  int(value) {
    if (value === null || value === undefined) return '—';
    return String(Math.round(Number(value)));
  },
  clock(epochSec) {
    if (!epochSec) return '—';
    const d = new Date(epochSec * 1000);
    const p = (n) => String(n).padStart(2, '0');
    return `${d.getFullYear()}-${p(d.getMonth() + 1)}-${p(d.getDate())} ` +
           `${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}`;
  },
  time(epochSec) {
    if (!epochSec) return '—';
    const d = new Date(epochSec * 1000);
    const p = (n) => String(n).padStart(2, '0');
    return `${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}`;
  },
  elapsed(sec) {
    if (sec === null || sec === undefined) return '—';
    const s = Math.floor(sec);
    return s < 60 ? `${s}초` : `${Math.floor(s / 60)}분 ${s % 60}초`;
  },
  base(path) {
    return String(path || '').split('/').pop();
  },
};
