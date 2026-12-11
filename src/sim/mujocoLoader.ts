import loadMujoco from '@mujoco/mujoco';

export type MujocoModule = Awaited<ReturnType<typeof loadMujoco>>;
export type MujocoModel = ReturnType<MujocoModule['MjModel']['mj_loadXML']>;
export type MujocoData = InstanceType<MujocoModule['MjData']>;

export interface LoadedSimulation {
  mujoco: MujocoModule;
  model: MujocoModel;
  data: MujocoData;
}

const SCENE_XML = 'pick_place.xml';

const YAM_FILES = [
  'pick_place.xml',
  'yam.xml',
  'assets/model2.stl',
  'assets/model2__2.stl',
  'assets/model2__3.stl',
  'assets/model2__4.stl',
  'assets/model2__5.stl',
  'assets/model2__6.stl',
  'assets/model2__7.stl',
  'assets/model2__8.stl',
  'assets/model2__9.stl',
  'assets/model2__10.stl',
  'assets/model2__11.stl',
  'assets/model2__12.stl',
  'assets/model2__13.stl',
  'assets/model2__14.stl',
  'assets/model2__15.stl',
  'assets/model2__16.stl',
  'assets/model2__17.stl',
];

function ensureDir(fs: MujocoModule['FS'], dirPath: string): void {
  const parts = dirPath.split('/').filter(Boolean);
  let current = '';
  for (const part of parts) {
    current += `/${part}`;
    if (!fs.analyzePath(current, false).exists) {
      fs.mkdir(current);
    }
  }
}

export async function loadYamSimulation(): Promise<LoadedSimulation> {
  const mujoco = await loadMujoco();
  const baseUrl = '/models/i2rt_yam';
  const vfsRoot = '/working/i2rt_yam';

  ensureDir(mujoco.FS, `${vfsRoot}/assets`);

  await Promise.all(
    YAM_FILES.map(async (relPath) => {
      const response = await fetch(`${baseUrl}/${relPath}`);
      if (!response.ok) {
        throw new Error(`Failed to fetch ${baseUrl}/${relPath} (${response.status})`);
      }
      const bytes = new Uint8Array(await response.arrayBuffer());
      const vfsPath = `${vfsRoot}/${relPath}`;
      const parentDir = vfsPath.slice(0, vfsPath.lastIndexOf('/'));
      ensureDir(mujoco.FS, parentDir);
      mujoco.FS.writeFile(vfsPath, bytes);
    })
  );

  const model = mujoco.MjModel.mj_loadXML(`${vfsRoot}/${SCENE_XML}`);
  const data = new mujoco.MjData(model);

  const homeKeyId = mujoco.mj_name2id(
    model,
    mujoco.mjtObj.mjOBJ_KEY.value,
    'home'
  );
  if (homeKeyId >= 0) {
    mujoco.mj_resetDataKeyframe(model, data, homeKeyId);
  }
  mujoco.mj_forward(model, data);

  return { mujoco, model, data };
}