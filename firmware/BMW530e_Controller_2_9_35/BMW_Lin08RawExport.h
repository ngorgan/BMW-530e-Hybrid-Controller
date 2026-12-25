#pragma once
// Only the existing MQTT task uses this exporter. Same authorized topic,
// no top-level "fw" key, so older dashboards ignore these diagnostic packets.
static void lin08RawNetworkTick(PubSubClient& mqtt){
  static uint32_t last=0,lastStats=0;
  static char payload[2048];
  const uint32_t now=millis();
  if(!mqtt.connected())return;
  // The totals must continue after the raw capture quotas are exhausted.
  if(!lastStats || now-lastStats>=15000U){
    int z=snprintf(payload,sizeof(payload),
      "{\"kind\":\"lin08_uart_stats_v1\",\"raw_fw\":\"%s\",\"ms\":%lu,"
      "\"uart0_ready\":%u,\"seen\":[%lu,%lu,%lu,%lu],\"headers\":%lu,\"overwritten\":%lu,\"uart_result_counts\":[%lu,%lu,%lu,%lu,%lu,%lu],\"uart_snapshots\":[%lu,%lu,%lu,%lu,%lu],\"uart_snapshot_max_age_us\":%lu,\"uart_flag_counts\":[%lu,%lu,%lu,%lu]}",FW_VERSION,(unsigned long)now,
      (unsigned)linPanelUartReady,
      (unsigned long)__atomic_load_n(&lin08RawQueue.seen[0],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&lin08RawQueue.seen[1],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&lin08RawQueue.seen[2],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&lin08RawQueue.seen[3],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&lin08HeadCount,__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&lin08CaptureOverwritten,__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&linPanelUartResults[0],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&linPanelUartResults[1],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&linPanelUartResults[2],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&linPanelUartResults[3],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&linPanelUartResults[4],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&linPanelUartResults[5],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&linPanelUartSnapshots[0],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&linPanelUartSnapshots[1],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&linPanelUartSnapshots[2],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&linPanelUartSnapshots[3],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&linPanelUartSnapshots[4],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&linPanelUartSnapshotMaxAge,__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&linPanelUartFlagCounts[0],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&linPanelUartFlagCounts[1],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&linPanelUartFlagCounts[2],__ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&linPanelUartFlagCounts[3],__ATOMIC_RELAXED));
    lastStats=now; // even a failed diagnostic publish must not flood the network task
    if(z>0 && (size_t)z<sizeof(payload))mqtt.publish(NET_TELEMETRY_TOPIC,payload,false);
    return;
  }
  if(now-last<500U)return;
  const auto* r=lin08RawQueue.peek();if(!r)return;
  last=now;
  int n=snprintf(payload,sizeof(payload),
    "{\"kind\":\"lin08_raw_v1\",\"raw_fw\":\"%s\",\"seq\":%lu,\"ms\":%lu,"
    "\"header_us\":%lu,\"response_us\":%lu,\"age_us\":%lu,\"context\":%lu,"
    "\"overwritten\":%lu,\"overruns\":%lu,\"attempts\":%lu,\"injected\":%lu,"
    "\"category\":%u,\"error\":%u,\"command\":%u,\"phase\":%u,\"tx_counter\":%u,"
    "\"active\":%u,\"slot\":%u,\"tx_outcome\":%u,\"bytes_valid\":%u,"
    "\"seen\":[%lu,%lu,%lu,%lu],\"saved\":[%lu,%lu,%lu,%lu],\"dropped\":[%lu,%lu,%lu,%lu],\"bytes\":[",
    FW_VERSION,(unsigned long)r->seq,(unsigned long)r->ms,(unsigned long)r->header,
    (unsigned long)r->response,(unsigned long)r->age,(unsigned long)r->context,
    (unsigned long)r->overwritten,(unsigned long)r->overruns,(unsigned long)r->attempts,(unsigned long)r->injected,
    (unsigned)r->category,(unsigned)r->error,(unsigned)r->command,(unsigned)r->phase,(unsigned)r->txCounter,
    (unsigned)r->commandActive,(unsigned)r->slot,(unsigned)r->txOutcome,(unsigned)r->bytesValid,
    (unsigned long)r->seen[0],(unsigned long)r->seen[1],(unsigned long)r->seen[2],(unsigned long)r->seen[3],
    (unsigned long)r->saved[0],(unsigned long)r->saved[1],(unsigned long)r->saved[2],(unsigned long)r->saved[3],
    (unsigned long)r->dropped[0],(unsigned long)r->dropped[1],(unsigned long)r->dropped[2],(unsigned long)r->dropped[3]);
  if(n<0 || (size_t)n>=sizeof(payload)){lin08RawQueue.pop();return;}
  size_t used=(size_t)n;
  for(unsigned i=0;i<9;++i){
    n=snprintf(payload+used,sizeof(payload)-used,"%s%u",i?",":"",(unsigned)r->bytes[i]);
    if(n<0 || (size_t)n>=sizeof(payload)-used){lin08RawQueue.pop();return;}used+=(size_t)n;
  }
  n=snprintf(payload+used,sizeof(payload)-used,
    "],\"rx_backend\":\"UART0\",\"uart_result\":%u,\"uart_count\":%u,\"uart_flags\":%lu,\"uart_snapshot_source\":%u,\"uart_snapshot_age_us\":%lu,\"uart_bytes\":[",
    (unsigned)r->uartResult,(unsigned)r->uartCount,(unsigned long)r->uartFlags,
    (unsigned)r->uartSnapshotSource,(unsigned long)r->uartSnapshotAge);
  if(n<0 || (size_t)n>=sizeof(payload)-used){lin08RawQueue.pop();return;}used+=(size_t)n;
  for(unsigned i=0;i<12;++i){
    n=snprintf(payload+used,sizeof(payload)-used,"%s%u",i?",":"",(unsigned)r->uartBytes[i]);
    if(n<0 || (size_t)n>=sizeof(payload)-used){lin08RawQueue.pop();return;}used+=(size_t)n;
  }
  n=snprintf(payload+used,sizeof(payload)-used,"],\"edges\":[");
  if(n<0 || (size_t)n>=sizeof(payload)-used){lin08RawQueue.pop();return;}used+=(size_t)n;
  for(unsigned i=0;i<r->n;++i){
    n=snprintf(payload+used,sizeof(payload)-used,"%s%u",i?",":"",(unsigned)r->edges[i]);
    if(n<0 || (size_t)n>=sizeof(payload)-used){lin08RawQueue.pop();return;}used+=(size_t)n;
  }
  if(used+3>sizeof(payload)){lin08RawQueue.pop();return;}
  payload[used++]=']';payload[used++]='}';payload[used]=0;
  if(mqtt.publish(NET_TELEMETRY_TOPIC,payload,false))lin08RawQueue.pop();
}
