/* Orthographic, camera-facing section of the actual simulated cave surface.
 * A small CPU z-buffer makes this work offline, including in browsers without WebGL.
 * Drawing the trajectory afterwards keeps position errors visible outside the walls.
 */
const drawCaveCutaway = (() => {
  const models = new WeakMap();
  const images = new WeakMap();

  function bytes(encoded) {
    const binary = atob(encoded);
    return Uint8Array.from(binary, c => c.charCodeAt(0));
  }

  function millimetres(encoded) {
    const raw = bytes(encoded);
    const view = new DataView(raw.buffer);
    return Float32Array.from({length: raw.length / 2}, (_, i) => view.getInt16(i * 2, true) / 1000);
  }

  function unpack(source) {
    let model = models.get(source);
    if (!model) {
      model = {
        positions: millimetres(source.positions),
        centers: millimetres(source.centers),
        normals: new Int8Array(bytes(source.normals).buffer),
        texels: bytes(source.texture),
      };
      models.set(source, model);
    }
    return model;
  }

  function render(source, view, ratio) {
    const {positions, centers, normals, texels} = unpack(source);
    const {rows, columns, texSize} = source;
    const {yaw, pitch, project} = view;
    const sy = Math.sin(yaw), cy = Math.cos(yaw), sp = Math.sin(pitch), cp = Math.cos(pitch);
    // Camera direction is perpendicular to the two existing plot projection axes.
    const dx = sy * cp, dy = -cy * cp, dz = sp;
    // Key light sits high and to screen left so relief tracks rotation naturally.
    const lx = .56 * dx - .41 * cy + .55 * (-sy * sp);
    const ly = .56 * dy - .41 * sy + .55 * (cy * sp);
    const lz = .56 * dz + .55 * cp;

    const layer = document.createElement('canvas');
    const width = layer.width = Math.ceil(view.width * ratio);
    const height = layer.height = Math.ceil(view.height * ratio);
    const ctx = layer.getContext('2d');
    const image = ctx.createImageData(width, height);
    const rgba = image.data;
    const depths = new Float32Array(width * height).fill(-Infinity);
    const n = rows * columns;
    const xs = new Float32Array(n), ys = new Float32Array(n), zs = new Float32Array(n);
    const cuts = new Float32Array(n), shades = new Float32Array(n);
    for (let r = 0; r < rows; r++) {
      const centerDepth = centers[3*r] * dx + centers[3*r+1] * dy + centers[3*r+2] * dz;
      let maxOffset = .04;
      for (let j = 0; j < columns; j++) {
        const i = r * columns + j, k = 3*i;
        const x = positions[k], y = positions[k+1], z = positions[k+2];
        const [sx, sy2] = project([0, x, y, z]);
        xs[i] = sx*ratio; ys[i] = sy2*ratio; zs[i] = x*dx + y*dy + z*dz;
        const offset = zs[i] - centerDepth;
        cuts[i] = offset; maxOffset = Math.max(maxOffset, Math.abs(offset));
        const ndotl = (normals[k]*lx + normals[k+1]*ly + normals[k+2]*lz) / 127;
        const facing = (normals[k]*dx + normals[k+1]*dy + normals[k+2]*dz) / 127;
        shades[i] = 28 + 87 * Math.max(0, ndotl) + 12 * Math.max(0, facing);
      }
      for (let j = 0; j < columns; j++) {
        const i = r * columns + j;
        cuts[i] = .13 - cuts[i]/maxOffset;
      }
    }
    function triangle(i0, i1, i2, u0, u1, u2, v0, v1, v2) {
      if (cuts[i0] <= 0 && cuts[i1] <= 0 && cuts[i2] <= 0) return;
      const x0=xs[i0], x1=xs[i1], x2=xs[i2], y0=ys[i0], y1=ys[i1], y2=ys[i2];
      const lowerX=Math.max(0, Math.ceil(Math.min(x0,x1,x2)-.5));
      const upperX=Math.min(width-1, Math.floor(Math.max(x0,x1,x2)-.5));
      const lowerY=Math.max(0, Math.ceil(Math.min(y0,y1,y2)-.5));
      const upperY=Math.min(height-1, Math.floor(Math.max(y0,y1,y2)-.5));
      if (lowerX>upperX || lowerY>upperY) return;
      const area=(y1-y2)*(x0-x2)+(x2-x1)*(y0-y2);
      if (Math.abs(area)<1e-5) return;
      const ax=(y1-y2)/area, ay=(x2-x1)/area, bx=(y2-y0)/area, by=(x0-x2)/area;
      for (let y=lowerY; y<=upperY; y++) {
        let a=ax*(lowerX+.5-x2)+ay*(y+.5-y2), b=bx*(lowerX+.5-x2)+by*(y+.5-y2);
        for (let x=lowerX; x<=upperX; x++,a+=ax,b+=bx) {
          const c=1-a-b;
          if (Math.min(a,b,c)<-1e-5) continue;
          const clip=a*cuts[i0]+b*cuts[i1]+c*cuts[i2];
          if (clip<0) continue;
          const depth=a*zs[i0]+b*zs[i1]+c*zs[i2];
          const screen=y*width+x;
          if (depth<=depths[screen]) continue;
          depths[screen]=depth;
          const u=a*u0+b*u1+c*u2, v=a*v0+b*v1+c*v2;
          const tx=Math.floor((u-Math.floor(u))*texSize), ty=Math.floor((v-Math.floor(v))*texSize);
          const stone=texels[ty*texSize+tx]/255;
          const light=a*shades[i0]+b*shades[i1]+c*shades[i2];
          const surface=light*(.65+.48*stone);
          // A narrow, mineral-coloured lip identifies the moving section.
          const rim=Math.max(0,1-clip/.07);
          const k=screen*4;
          rgba[k]   =surface*.99+4 + rim*44;
          rgba[k+1] =surface*.99+10+ rim*35;
          rgba[k+2] =surface*.84+13+ rim*22;
          rgba[k+3] =255;
        }
      }
    }
    for (let r=0; r<rows-1; r++) {
      const u0=source.u[r], u1=source.u[r+1];
      for (let j=0; j<columns; j++) {
        const a=r*columns+j, b=a+columns, c=r*columns+(j+1)%columns, d=c+columns;
        const v0=4*j/columns, v1=4*(j+1)/columns;
        triangle(a,b,c,u0,u1,u0,v0,v0,v1);
        triangle(c,b,d,u0,u1,u1,v1,v0,v1);
      }
    }
    ctx.putImageData(image,0,0);
    return layer;
  }

  return function drawCaveCutaway(ctx, source, view) {
    if (!source || !view.width || !view.height) return;
    // Route playback reuses the layer; orbiting, rescaling, or resizing repaints it.
    const ratio = Math.min(1.5, Math.max(1, window.devicePixelRatio || 1));
    const origin = view.project([0,0,0,0]);
    const key = [view.width,view.height,ratio,view.yaw,view.pitch,view.scale,...origin].join('/');
    let cached = images.get(ctx.canvas);
    if (!cached || cached.key!==key || cached.source!==source) {
      cached={key,source,layer:render(source,view,ratio)};
      images.set(ctx.canvas,cached);
    }
    ctx.save();
    ctx.drawImage(cached.layer,0,0,view.width,view.height);
    ctx.restore();
  };
})();
