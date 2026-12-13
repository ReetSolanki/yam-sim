export type TaskId = 'pick_place_bin' | 'webcam_teleop';

export interface TaskDefinition {
  id: TaskId;
  label: string;
  implemented: boolean;
}

export const TASKS: TaskDefinition[] = [
  { id: 'pick_place_bin', label: '1. Pick & Place into Bin', implemented: true },
  { id: 'webcam_teleop', label: '2. Webcam Teleop', implemented: true },
];