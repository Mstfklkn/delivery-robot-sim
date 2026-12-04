/**
 * Procedural canvas textures (no image assets needed). Return null outside a browser so
 * environment classes can still be constructed in Node tests.
 */
import * as THREE from 'three'

function createCanvas(size) {
  if (typeof document === 'undefined') return null
  const canvas = document.createElement('canvas')
  canvas.width = size
  canvas.height = size
  return canvas
}

/** Polished concrete with subtle mottling and saw-cut expansion joints at the tile edges. */
export function createConcreteTexture(size = 512) {
  const canvas = createCanvas(size)
  if (!canvas) return null
  const ctx = canvas.getContext('2d', { willReadFrequently: true })
  ctx.fillStyle = '#c4c6c8'
  ctx.fillRect(0, 0, size, size)
  // Low-frequency mottling
  for (let i = 0; i < 260; i++) {
    const x = Math.random() * size
    const y = Math.random() * size
    const r = 10 + Math.random() * 60
    const shade = 180 + Math.floor(Math.random() * 30)
    ctx.fillStyle = `rgba(${shade},${shade},${shade + 3},0.08)`
    ctx.beginPath()
    ctx.arc(x, y, r, 0, Math.PI * 2)
    ctx.fill()
  }
  // Fine speckle
  const image = ctx.getImageData(0, 0, size, size)
  for (let i = 0; i < image.data.length; i += 4) {
    const n = (Math.random() - 0.5) * 14
    image.data[i] += n
    image.data[i + 1] += n
    image.data[i + 2] += n
  }
  ctx.putImageData(image, 0, 0)
  // Expansion joints on the tile border
  ctx.strokeStyle = 'rgba(110,112,116,0.3)'
  ctx.lineWidth = 2
  ctx.strokeRect(1, 1, size - 2, size - 2)

  const texture = new THREE.CanvasTexture(canvas)
  texture.colorSpace = THREE.SRGBColorSpace
  texture.anisotropy = 8
  return texture
}

/** Diagonal yellow/black hazard stripes. */
export function createHazardTexture(size = 128) {
  const canvas = createCanvas(size)
  if (!canvas) return null
  const ctx = canvas.getContext('2d', { willReadFrequently: true })
  ctx.fillStyle = '#f2b705'
  ctx.fillRect(0, 0, size, size)
  ctx.fillStyle = '#151515'
  const stripe = size / 4
  for (let i = -size; i < size * 2; i += stripe * 2) {
    ctx.beginPath()
    ctx.moveTo(i, 0)
    ctx.lineTo(i + stripe, 0)
    ctx.lineTo(i + stripe - size, size)
    ctx.lineTo(i - size, size)
    ctx.closePath()
    ctx.fill()
  }
  const texture = new THREE.CanvasTexture(canvas)
  texture.colorSpace = THREE.SRGBColorSpace
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping
  return texture
}
