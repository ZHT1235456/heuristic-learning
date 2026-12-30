const paths = {
  settings: '<path d="M3 7h3m6 0h9M3 17h9m6 0h3"/><circle cx="9" cy="7" r="2.8"/><circle cx="15" cy="17" r="2.8"/>',
  pin: '<path d="M12 16v5m-5-18h10m-9 0v7l-3 4v1h14v-1l-3-4V3"/>',
  ground: '<path d="m12 4 10 5-10 5L2 9zM2.6 14.9l9.4 4.7 9.4-4.7"/>',
  camera: '<path d="M4.5 7h3l1.6-2.4h5.8L16.5 7h3a2 2 0 0 1 2 2v8.5a2 2 0 0 1-2 2h-15a2 2 0 0 1-2-2V9a2 2 0 0 1 2-2Z"/><circle cx="12" cy="12.9" r="3.8"/>',
  help: '<circle cx="12" cy="12" r="9"/><path d="M9.4 9.1a2.7 2.7 0 0 1 5.3.6c0 1.9-2.7 2-2.7 4M12 16.8v.05"/>',
  expand: '<path d="M4 9V4h5m6 0h5v5M4 15v5h5m6 0h5v-5"/>',
  shrink: '<path d="M9 4v5H4m11-5v5h5M9 20v-5H4m11 5v-5h5"/>',
  close: '<path d="m6 6 12 12m0-12L6 18"/>',
  track: '<circle cx="4.2" cy="17.5" r="1.85"/><circle cx="19.8" cy="17.5" r="1.85"/><path d="M4.6 15.4C5.8 2.1 18.2 2.1 19.4 15.4" stroke-dasharray="2 3.1"/><circle cx="12" cy="5.5" r="2.25" fill="currentColor" stroke="none"/>',
  reset: '<path d="M7 3H4a1 1 0 0 0-1 1v3m14-4h3a1 1 0 0 1 1 1v3M7 21H4a1 1 0 0 1-1-1v-3m14 4h3a1 1 0 0 0 1-1v-3"/><circle cx="12" cy="12" r="4.1"/>',
  play: '<path d="M6.5 5.4c0-1.4 1-2 2.2-1.3l11 6.6c1.1.7 1.1 1.9 0 2.6l-11 6.6c-1.2.7-2.2.1-2.2-1.3Z" stroke="none" fill="currentColor"/>',
  pause: '<path d="M8.5 5.6v12.8M15.5 5.6v12.8" stroke-width="3.9" stroke-linecap="round"/>',
  restart: '<path d="M4.8 5.7v12.6" stroke-width="2.1"/><path d="M18.8 5.8q0-1.8-1.7-.72l-8.7 5.8q-1.7 1.12 0 2.24l8.7 5.8q1.7 1.08 1.7-.72Z" fill="currentColor" stroke="none"/>',
  replay: '<path d="M4 10a8 8 0 1 1 .4 5.5M4 4.3v6h6" stroke-width="2.1"/>',
  loop: '<path d="M3 11V9.7A3.7 3.7 0 0 1 6.7 6H20m-3.2-3.2L20 6l-3.2 3.2M21 13v1.3a3.7 3.7 0 0 1-3.7 3.7H4m3.2-3.2L4 18l3.2 3.2"/>',
  angle: '<path d="m6 14.5 6-6 6 6"/>',
  back: '<path d="M19 12H4m7-7-7 7 7 7"/>',
}
export type Icon = keyof typeof paths
export function icon(name: Icon) {
  return `<svg class="icon" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-linecap="round" stroke-linejoin="round" stroke-width="1.65" aria-hidden="true">${paths[name]}</svg>`
}
export function label(btn: HTMLButtonElement, name: string, glyph: Icon) {
  btn.setAttribute('aria-label', name)
  btn.title = name
  btn.innerHTML = icon(glyph)
}
