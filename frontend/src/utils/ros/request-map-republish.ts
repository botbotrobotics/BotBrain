import * as ROSLIB from 'roslib';

/**
 * Service that makes the map server republish on /map.
 *
 * /map is published transient_local and only on change, while rosbridge
 * subscribes volatile — so a client that connects after the last publish never
 * receives the latched map. Calling this service forces a republish.
 */
export const UPDATE_MAP_SERVICE = '/update_map_server';

/** Only /map is served by the map server; costmaps publish continuously. */
export const REPUBLISH_TOPICS = ['/map'];

/** Give up periodic triggering after this many tries (~1 min at 5s). */
export const MAX_REPUBLISH_ATTEMPTS = 12;

export function canRepublishTopic(topicName: string): boolean {
  return REPUBLISH_TOPICS.includes(topicName);
}

/**
 * Asks the map server to republish the map. Safe to call repeatedly: the
 * service is a std_srvs/Trigger whose only effect is the republish.
 */
export function requestMapRepublish(ros: ROSLIB.Ros): void {
  try {
    const service = new ROSLIB.Service({
      ros,
      name: UPDATE_MAP_SERVICE,
      serviceType: 'std_srvs/srv/Trigger',
    });

    // Trigger takes no request parameters.
    service.callService(
      {},
      () => {
        // The republished map arrives on the topic subscription.
      },
      (err: string) => {
        console.warn(`[Map] ${UPDATE_MAP_SERVICE} call failed:`, err);
      }
    );
  } catch (err) {
    console.warn(`[Map] could not call ${UPDATE_MAP_SERVICE}:`, err);
  }
}
