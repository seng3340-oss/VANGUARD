// Run with mongosh against the local Vanguard server.
const store = db.getSiblingDB("vanguard");
const nullable = type => ({bsonType: [type, "null"]});
const date = {bsonType: "date"};
const string = {bsonType: "string", minLength: 1};
const numeric = ["double", "int", "long", "decimal"];
const number = {bsonType: numeric};
const optionalNumber = {bsonType: [...numeric, "null"]};
const video = {
  videoConnected: nullable("bool"),
  lastVideoReceivedAt: nullable("date")
};
const detection = {
  bsonType: ["object", "null"], required: ["kind", "occurredAt"],
  properties: {kind: string, occurredAt: date}
};
const schemas = {
  cctv_states: {_id: string, ...video, lastDetection: detection},
  amr_states: {
    _id: string, ...video,
    position: {
      bsonType: ["object", "null"], required: ["frameId", "x", "y"],
      properties: {frameId: string, x: number, y: number}
    },
    cameraHeadingDeg: {...optionalNumber, minimum: 0, exclusiveMaximum: true, maximum: 360},
    batteryPct: {...optionalNumber, minimum: 0, maximum: 100},
    task: nullable("string"), updatedAt: nullable("date")
  },
  events: {
    _id: string, sourceType: {enum: ["cctv", "amr", "control"]},
    sourceId: string, kind: string, occurredAt: date, receivedAt: date,
    warning: {bsonType: "bool"}, message: string, payload: {bsonType: "object"}
  }
};
for (const [name, properties] of Object.entries(schemas)) {
  const validator = {$jsonSchema: {bsonType: "object", required: Object.keys(properties), properties}};
  if (name === "events") {
    properties.site_state = {
      bsonType: "object", required: ["status", "updatedAt", "causeEventId"],
      properties: {
        status: {enum: ["unknown", "safe", "terror"]},
        updatedAt: nullable("date"), causeEventId: nullable("string")
      }
    };
  }
  if (!store.getCollectionNames().includes(name)) {
    store.createCollection(name, {validator});
  } else {
    const result = store.runCommand({collMod: name, validator});
    if (!result.ok) throw new Error(result.errmsg);
  }
}
store.events.createIndex({occurredAt: -1, _id: -1});
store.events.createIndex({sourceId: 1, occurredAt: -1});
const emptyVideo = {videoConnected: null, lastVideoReceivedAt: null};
function seed(collection, id, fields) {
  collection.updateOne({_id: id}, {$setOnInsert: fields}, {upsert: true});
}
for (const id of ["cctv1", "cctv2"]) {
  seed(store.cctv_states, id, {...emptyVideo, lastDetection: null});
}
for (const id of ["robot2", "robot8"]) {
  seed(store.amr_states, id, {...emptyVideo, position: null, cameraHeadingDeg: null,
    batteryPct: null, task: null, updatedAt: null});
}
// Run migration with writers paused. Preserve the original snapshot until verified.
const legacy = store.getCollectionNames().includes("site_state");
const previous = legacy ? store.site_state.findOne({_id: "site"}) : null;
if (legacy && store.site_state.countDocuments({}) !== (previous ? 1 : 0)) {
  throw Error("Unexpected site_state documents; review before migration.");
}
const state = previous ? {...previous} : {status: "unknown", updatedAt: null, causeEventId: null};
delete state._id;
const now = new Date();
const initialId = "site-state-initial";
seed(store.events, initialId, {
  sourceType: "control", sourceId: "site", kind: "site_state_snapshot",
  occurredAt: state.updatedAt ?? now, receivedAt: now, warning: false,
  message: "현장 상태 초기 스냅샷", payload: {}, site_state: state
});
const stored = store.events.findOne({_id: initialId});
if (stored.kind !== "site_state_snapshot" || !stored.site_state ||
    (previous && EJSON.stringify(stored.site_state) !== EJSON.stringify(state))) {
  throw Error("Snapshot verification failed; retained original collection.");
}
store.events.createIndex({"site_state.updatedAt": -1, _id: -1},
  {partialFilterExpression: {site_state: {$exists: true}}});
if (legacy) store.site_state.drop();
