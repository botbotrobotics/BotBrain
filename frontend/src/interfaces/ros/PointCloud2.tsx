import { Header } from './Header';

/** sensor_msgs/msg/PointField datatype constants */
export const PointFieldDatatype = {
  INT8: 1,
  UINT8: 2,
  INT16: 3,
  UINT16: 4,
  INT32: 5,
  UINT32: 6,
  FLOAT32: 7,
  FLOAT64: 8,
} as const;

export interface PointField {
  name: string;
  offset: number;
  datatype: number;
  count: number;
}

export interface PointCloud2 {
  header: Header;
  height: number;
  width: number;
  fields: PointField[];
  is_bigendian: boolean;
  point_step: number;
  row_step: number;
  /** CBOR → Uint8Array (view into the websocket frame buffer); JSON → base64 string */
  data: Uint8Array | ArrayBuffer | number[] | string;
  is_dense: boolean;
}
