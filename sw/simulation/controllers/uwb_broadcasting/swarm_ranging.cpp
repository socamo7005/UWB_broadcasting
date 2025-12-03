#include "swarm_ranging.h"

#include <algorithm>

#include "main.h"
#include "uwb_channel.h"
#include "ekf_types.h"
#include "draw.h"
#include "trigonometry.h"

#define RANGING_EVALUATION_DT 1 // seconds
#define ANIMATION_TIMEOUT 0.5f
#define TIMEOUT_NO_ANSWER 5.0f // seconds

#define RSSI_HYSTERESIS 2.0f // dBm
#define PRIORITY_HYSTERESIS 2 // priority levels

SwarmRanging::SwarmRanging(){
    for (uint8_t i=0; i<TX_HISTORY_LEN; i++){
        _tx_history[i].full = 0;
        _seq_history[i] = 0;
    }
}

void SwarmRanging::init(const uint16_t ID){
    _self_id = ID;
    _agents_in_tx_queue = 0;
    _priority = 0;
    environment.uwb_channel.join(_self_id);
}

// keep? what is it ordering
void SwarmRanging::order_by_rssi(){
    /**
     *  order by rssi (insertion sort since we assume the array is already
     *  close to ordered)
     */
    for (uint16_t i_tbs=1; i_tbs<_agents.size(); i_tbs++){
        uint16_t i_now = i_tbs;
        while (i_now>0 && (_agents[i_now].rssi>_agents[i_now-1].rssi)){
            std::swap(_agents[i_now], _agents[i_now-1]);
            i_now--;
        }
    }
}
// change
uint16_t SwarmRanging::get_storage_index(const uint16_t agent_id){
    bool agent_known = false;
    uint16_t storage_idx;
    for (uint16_t idx=0; idx<_agents.size(); idx++){
        if ( _agents[idx].id == agent_id){
            storage_idx = idx;
            agent_known = true;
            break;
        }
    }

    if (!agent_known){
        ranging_table_t new_agent = {.id = agent_id};
        _agents.push_back(new_agent);
        storage_idx = _agents.size()-1;
    }
    return storage_idx;
}
// returns a boolean of weather the sequence number is known
bool SwarmRanging::get_tx_time(const uint8_t seq, uwb_time_t &tx_time){
    bool seq_is_known = false;
    tx_time.full = 0;
    
    for (uint8_t i_hist=0; i_hist<TX_HISTORY_LEN; i_hist++){
        if (seq == _seq_history[i_hist]){
            tx_time = _tx_history[i_hist];
            seq_is_known = true;
        };
    }

    return seq_is_known;
}
/// --- KEEP ---
void SwarmRanging::process_remote_tx_time(ranging_table_t &agentB, const uwb_time_t &tx_time, const uint8_t seq){
    // remote tx time belongs to either response or report message
    if (agentB.seq[RESPONSE] == seq){
        memcpy(&agentB.tx_time[RESPONSE].raw, &tx_time, 5);
    } else if (agentB.seq[REPORT] == seq){
        memcpy(&agentB.tx_time[REPORT].raw, &tx_time, 5);
    }
}
/// --- KEEP ---
/// It adds timestamps to the correspoding table, and clears the table if needed
void SwarmRanging::add_timestamps_response(ranging_table_t &agentB, const uwb_time_t &msg_rx, const srp_source_block_t &src, const srp_agent_block_t &msg_agent_block){
    // Always set reception timestamp to initiate new ranging sequence when poll is too far back
    agentB.seq[RESPONSE] = src.seq;
    memcpy(&agentB.rx_time[RESPONSE].raw, &msg_rx.raw, 5);

    if (get_tx_time(msg_agent_block.last_seq, agentB.tx_time[POLL])){
        agentB.seq[POLL] = msg_agent_block.last_seq;
        memcpy(&agentB.rx_time[POLL].raw, &msg_agent_block.last_rx, 5);
    } else {
        // poll too far back, remove poll information from table
        agentB.tx_time[POLL].full = 0;
        agentB.rx_time[POLL].full = 0;
    }
}
// it adds timestaps hoping it will finish the table.
// if it's missing the response it calls the response function
// if it's not enough it clears the table and starts again
void SwarmRanging::add_timestamps_report(ranging_table_t &agentB, const uwb_time_t &msg_rx, const srp_source_block_t &src, const srp_agent_block_t &msg_agent_block){
    if (agentB.tx_time[RESPONSE].full == 0){
        // We never got a tx time for the response, use this msg as response instead
        add_timestamps_response(agentB, msg_rx, src, msg_agent_block);
    } else {
        if (get_tx_time(msg_agent_block.last_seq, agentB.tx_time[FINAL])){
            // Add as report if tx timestamp of last msg still known
            agentB.seq[FINAL] = msg_agent_block.last_seq;
            agentB.seq[REPORT] = src.seq;

            // memcpy(&agentB.tx_time[RESPONSE].raw, &src.last_tx, 5);
            memcpy(&agentB.rx_time[FINAL].raw, &msg_agent_block.last_rx, 5);
            memcpy(&agentB.rx_time[REPORT].raw, &msg_rx.raw, 5);
            // std::cout << _self_id << " - add report success " << agentB.id << "|" << (int) src.seq << std::endl;
        } else {
            // last transmission to long ago, clear ranging table and start again with this msg
            // std::cout << _self_id << " - add report failed " << agentB.id << "|" << (int) src.seq << std::endl;
            clear_timestamps(agentB);
            agentB.seq[RESPONSE] = src.seq;
            memcpy(&agentB.rx_time[RESPONSE].raw, &msg_rx.raw, 5);
        }
    } 
}
// Empties the table
void SwarmRanging::clear_timestamps(ranging_table_t &agentB){
    for (uint8_t i=0; i<MSG_TYPE_DIM; i++){
        agentB.tx_time[i].full = 0;
        agentB.rx_time[i].full = 0;
    }
}
// Shifts the timestamps when the table is full
void SwarmRanging::shift_timestamps(ranging_table_t &agentB){
    agentB.rx_time[POLL] = agentB.rx_time[FINAL];
    agentB.tx_time[POLL] = agentB.tx_time[FINAL];
    agentB.seq[POLL] = agentB.seq[FINAL];
    agentB.rx_time[RESPONSE] = agentB.rx_time[REPORT];
    agentB.tx_time[RESPONSE] = agentB.tx_time[REPORT];
    agentB.seq[RESPONSE] = agentB.seq[REPORT];
    agentB.rx_time[FINAL].full = 0;
    agentB.tx_time[FINAL].full = 0;
    agentB.rx_time[REPORT].full = 0;
    agentB.tx_time[REPORT].full = 0;
    // agentB.seq[REPORT]= 0;
}


// change
void SwarmRanging::send_ranging_ping(float vx, float vy)
{
    // Initialize Swarm Ranging Ping
    swarm_ranging_ping_t tx_ping;
    memset(&tx_ping, 0, sizeof(swarm_ranging_ping_t));
    tx_ping.header_s.sourceAddress = (uint64_t) _self_id;
    
    tx_ping.sender.seq = _seq_history[0] + 1;
    tx_ping.sender.priority = _priority;
    memcpy(&tx_ping.sender.last_tx, _tx_history[0].raw, 5);
    
    // Convert inputs to 16 bit integers to save bandwidth
    tx_ping.sender.velocities[0] = (int16_t)(vx * 1000);
    tx_ping.sender.velocities[1] = (int16_t)(vy * 1000);  

    uint8_t ag_slot = 0;
    // Collect candidates (agents with connected = true)
    std::vector<uint16_t> candidates;
    candidates.reserve(_agents.size());
    for (uint16_t iAgent = 0; iAgent < _agents.size(); ++iAgent) {
        if (_agents[iAgent].connected) {
            candidates.push_back(iAgent);
        }
    }

    // If there are more candidates than slots, pick a random subset without repeats.
    std::vector<uint16_t> selected;
    std::vector<uint16_t> not_selected;
    if (!candidates.empty()) {
        if (candidates.size() <= MAX_MESSAGES_IN_PING) {
            selected = candidates; // include all
        } else {
            // shuffle deterministically using sim time + self id as seed to vary across pings
            std::mt19937 rng((uint32_t)((simtime_seconds*1000) + _self_id));
            std::shuffle(candidates.begin(), candidates.end(), rng);
            selected.assign(candidates.begin(), candidates.begin() + MAX_MESSAGES_IN_PING);
            // Create a vector to store the indices of agents that were not selected
            not_selected.assign(candidates.begin() + MAX_MESSAGES_IN_PING, candidates.end());
        }
    }

    // Mark selected agents into the packet (no repeats) and clear their queue flags
    for (uint16_t idx : selected) {
        if (ag_slot >= MAX_MESSAGES_IN_PING) break;
        tx_ping.agents[ag_slot].id = _agents[idx].id;
        tx_ping.agents[ag_slot].last_range = _agents[idx].last_range_mm;
        _agents[idx].last_range_mm = 0; // Only send range once when it is fresh

        if (_agents[idx].rx_time[REPORT].full != 0){
            memcpy(&tx_ping.agents[ag_slot].last_rx, _agents[idx].rx_time[REPORT].raw, 5);
            tx_ping.agents[ag_slot].last_seq = _agents[idx].seq[REPORT];
        } else if (_agents[idx].rx_time[RESPONSE].full != 0){
            memcpy(&tx_ping.agents[ag_slot].last_rx, _agents[idx].rx_time[RESPONSE].raw, 5);
            tx_ping.agents[ag_slot].last_seq = _agents[idx].seq[RESPONSE];
        } else {
            memset(&tx_ping.agents[ag_slot].last_rx, 0, 5);
            tx_ping.agents[ag_slot].last_seq = 0;
        }

        ag_slot++;
    }
    // Fill missing ids
    tx_ping.missing_ids = {};
    uint8_t missing_slot = 0;
    for (uint16_t idx : not_selected) {
        if (missing_slot >= (MAX_AGENTS_IN_PING - MAX_MESSAGES_IN_PING)) break;
        tx_ping.missing_ids.missing_ids[missing_slot] = _agents[idx].id;
        missing_slot++;
    }

    environment.uwb_channel.send_srp(tx_ping);

    // progress the tx history (on the drone, this should happen in the tx callback)
    for (uint8_t i=TX_HISTORY_LEN-1; i>0; i--){
        _tx_history[i] = _tx_history[i-1];
        _seq_history[i] = _seq_history[i-1];
    }
    _seq_history[0] = tx_ping.sender.seq;
    _tx_history[0].full = (uint64_t) (simtime_seconds*1000); // actual tx timestamp
}

// change
void SwarmRanging::process_incoming_data(const float time_now)
{
    _direct_range_buffer.clear();
    _secondary_range_buffer.clear();
    _input_buffer.clear();

    uwb_time_t rx_timestamp = {.full = (uint64_t) (time_now*1000)};

    _srp_buffer_mutex.lock();
    if (_srp_buffer.size() == _rssi_buffer.size()){
        for (uint16_t i_ping=0; i_ping<_srp_buffer.size(); i_ping++){
            process_ranging_ping(rx_timestamp, _srp_buffer[i_ping], _rssi_buffer[i_ping], _input_buffer, time_now);
        }
    }
    _srp_buffer.clear();
    _rssi_buffer.clear();
    _srp_buffer_mutex.unlock();

    calculate_direct_ranges(time_now);
    
    // update animation buffer
    for (uint16_t iRange=0; iRange<_direct_range_buffer.size(); iRange++){
        _animation_buffer.push_back(_direct_range_buffer[iRange]);
    }
    for (uint16_t iRange=0; iRange<_secondary_range_buffer.size(); iRange++){
        _animation_buffer.push_back(_secondary_range_buffer[iRange]);
    }
}

void SwarmRanging::get_new_ranging(std::vector<ekf_range_measurement_t> &ranges, std::vector<ekf_input_t> &inputs)
{
    for (uint16_t iRange=0; iRange<_direct_range_buffer.size(); iRange++){
        ranges.push_back(_direct_range_buffer[iRange]);
    }

    for (uint16_t iRange=0; iRange<_secondary_range_buffer.size(); iRange++){
        ranges.push_back(_secondary_range_buffer[iRange]);
    }

    for(uint16_t iInput=0; iInput<_input_buffer.size(); iInput++){
        inputs.push_back(_input_buffer[iInput]);
    }
    
}

void SwarmRanging::get_all_ranging(std::vector<ekf_range_measurement_t> &ranges, std::vector<ekf_input_t> &inputs, const float time){
    // std::vector<swarm_ranging_ping_t> rx_pings;
    // environment.uwb_channel.receive_all_srp(&rx_pings);
    _srp_buffer_mutex.lock();
    for (uint16_t iPing=0; iPing<_srp_buffer_not_in_range.size(); iPing++){
        ekf_input_t new_input = {.id = (uint16_t) _srp_buffer_not_in_range[iPing].header_s.sourceAddress,
                            .vx = _srp_buffer_not_in_range[iPing].sender.velocities[0]/1000.0f,
                            .vy = _srp_buffer_not_in_range[iPing].sender.velocities[1]/1000.0f,
                            .timestamp = time};
        inputs.push_back(new_input);
    
        for (uint8_t iAgent=0; iAgent<_srp_buffer_not_in_range[iPing].sender.priority; iAgent++){
            if (_srp_buffer_not_in_range[iPing].agents[iAgent].last_range != 0){
                ekf_range_measurement_t new_range = {.id_A = (uint16_t) _srp_buffer_not_in_range[iPing].header_s.sourceAddress,
                                                .id_B = _srp_buffer_not_in_range[iPing].agents[iAgent].id,
                                                .range = _srp_buffer_not_in_range[iPing].agents[iAgent].last_range/1000.0f,
                                                .timestamp = time};
                ranges.push_back(new_range);
            }    
        }
        
    }
    _srp_buffer_not_in_range.clear();
    _srp_buffer_mutex.unlock();
    // finally, add data from in-range pings
    get_new_ranging(ranges, inputs);
}

// finish
void SwarmRanging::process_ranging_ping(uwb_time_t &rx_time, const swarm_ranging_ping_t &msg, float rssi, std::vector<ekf_input_t> &inputs, const float time)
{
    uint16_t src_id = (uint16_t) msg.header_s.sourceAddress;
    uint8_t priority = msg.sender.priority;
    // Case1: We both know each other
    if (knows_me(msg) && i_know_them(src_id)){
        add_message_to_table(rx_time, msg, rssi, inputs, time);
    }
    else if (!i_know_them(src_id) && judge_access(rssi, priority, src_id)){
    // Case2: They know me, but I don't know them. Judge access
        add_message_to_table(rx_time, msg, rssi, inputs, time);
    }
    else if (!knows_me(msg) && i_know_them(src_id) && !check_drop(rssi, priority, src_id)){
        // Case3: I know them, but they don't know me. Check if drop
        add_message_to_table(rx_time, msg, rssi, inputs, time);
    }
    else if (is_urgent(rssi, priority)){
        // Case4: We don't know each other. Check if urgency
        add_message_to_table(rx_time, msg, rssi, inputs, time);
    }

}

bool SwarmRanging::knows_me(const swarm_ranging_ping_t &msg){
    bool knows = false;
    for (uint8_t i_agent=0; i_agent<msg.sender.priority; i_agent++){
        if(msg.agents[i_agent].id == _self_id){
            knows = true;
            break;
        }
    }
    for (uint8_t i_missing=0; i_missing<(MAX_AGENTS_IN_PING - MAX_MESSAGES_IN_PING); i_missing++){
        if(msg.missing_ids.missing_ids[i_missing] == _self_id){
            knows = true;
            break;
        }
    }
    return knows;
}

bool SwarmRanging::i_know_them(const uint16_t agent_id){
    bool know = false;
    for (uint16_t i_agent=0; i_agent<_agents.size(); i_agent++){
        if(_agents[i_agent].id == agent_id && _agents[i_agent].connected){
            know = true;
            break;
        }
    }
    return know;
}

/**
 * @brief Decide whether an agent is eligible to be included in the next TX message.
 * To add an agent, another agent must be disconnected
 */
bool SwarmRanging::judge_access(float rssi, uint8_t priority, uint16_t agent_id)
{ // Not connected to enough drones, so let them in. Increase my priority count
    if (_priority < MAX_MESSAGES_IN_PING) {
        uint16_t idx = get_storage_index(agent_id);
        _agents[idx].priority = priority;
        _agents[idx].rssi = rssi;
        _agents[idx].connected = true;
        _priority++;
        return true;
    }
    // else judge by criteria: if it's cirtical, or is a significant improvement
    int16_t priority_idx = get_idx_lowest_priority_connected_agent();
    int16_t rssi_idx = get_idx_min_rssi_connected_agent();
    if (priority < CRITICAL_PRIORITY || priority < _agents[priority_idx].priority - PRIORITY_HYSTERESIS) {
        _agents[priority_idx].connected = false;
        uint16_t idx = get_storage_index(agent_id);
        _agents[idx].priority = priority;
        _agents[idx].rssi = rssi;
        _agents[idx].connected = true;
        return true;
    }
    if (rssi > CRITICAL_RSSI || rssi > _agents[rssi_idx].rssi + RSSI_HYSTERESIS) {
        _agents[rssi_idx].connected = false;
        uint16_t idx = get_storage_index(agent_id);
        _agents[idx].priority = priority;
        _agents[idx].rssi = rssi;
        _agents[idx].connected = true;
        return true;
    }
    return false;
}

/**
 * @brief Decide whether an agent entry should be dropped from storage.
 * Criteria (example): not seen nor ranged for a longer timeout.
 */
bool SwarmRanging::check_drop(float rssi, uint8_t priority, uint16_t agent_id)
{
    if (is_urgent(rssi, priority)) return false;
    uint16_t idx = get_storage_index(agent_id);
    if ((simtime_seconds - _agents[idx].t_last_seen) > TIMEOUT_NO_ANSWER) return true;
    return false;
}

/**
 * @brief Decide whether an agent's data is urgent and should be prioritized.
 * Criteria (example): fresh range available or high RSSI or explicit queue priority.
 */
bool SwarmRanging::is_urgent(float rssi, uint8_t priority) const
{
    // else consider high RSSI as urgent (example threshold)
    if (rssi > CRITICAL_RSSI || priority < CRITICAL_PRIORITY) return true;
    return false;
}

int16_t SwarmRanging::get_idx_lowest_priority_connected_agent() const
{
    uint8_t max_priority = 0;
    int16_t idx_max_priority = -1;
    for (uint16_t i = 0; i < _agents.size(); ++i) {
        if (_agents[i].connected && _agents[i].priority >= max_priority) {
            max_priority = _agents[i].priority;
            idx_max_priority = (int16_t)i;
        }
    }
    return idx_max_priority;
}

int16_t SwarmRanging::get_idx_min_rssi_connected_agent() const
{
    float min_rssi = std::numeric_limits<float>::infinity();
    int16_t idx_min_rssi = -1;
    for (uint16_t i = 0; i < _agents.size(); ++i) {
        if (_agents[i].connected && _agents[i].rssi < min_rssi) {
            min_rssi = _agents[i].rssi;
            idx_min_rssi = (int16_t)i;
        }
    }
    return idx_min_rssi;
}

void SwarmRanging::add_message_to_table(uwb_time_t &rx_time, const swarm_ranging_ping_t &msg, float rssi, std::vector<ekf_input_t> &inputs, const float time){
    uint16_t src_id = (uint16_t) msg.header_s.sourceAddress;
    uint16_t storage_idx = get_storage_index(src_id);
    _agents[storage_idx].rssi = rssi;
    _agents[storage_idx].t_last_seen = time;

    // Read sender block (ekf inputs)
    ekf_input_t new_input = {.id = (uint16_t) msg.header_s.sourceAddress,
                            .vx = msg.sender.velocities[0]/1000.0f,
                            .vy = msg.sender.velocities[1]/1000.0f,
                            //.rssi = rssi,
                            .timestamp = time};
    inputs.push_back(new_input);

    // Check if we need to know the tx timestamp of the last message
    uint8_t last_seq = msg.sender.seq-1;
    uwb_time_t last_tx = {.full = 0};
    memcpy(&last_tx, &msg.sender.last_tx, 5);
    process_remote_tx_time(_agents[storage_idx], last_tx, last_seq);

    // Process agent blocks (range measurements)
    for (uint8_t i_agent=0; i_agent<msg.sender.priority; i_agent++){
        if(msg.agents[i_agent].id == _self_id){
            // this block is for me (timestamps)
            if(_agents[storage_idx].rx_time[RESPONSE].full == 0){
                // First message from this agent > RESPONSE type
                clear_timestamps(_agents[storage_idx]);
                add_timestamps_response(_agents[storage_idx], rx_time, msg.sender, msg.agents[i_agent]);
            } else if(_agents[storage_idx].rx_time[REPORT].full != 0){
                // Ranging Table is full already (2nd REPORT)
                shift_timestamps(_agents[storage_idx]);
                add_timestamps_report(_agents[storage_idx], rx_time, msg.sender, msg.agents[i_agent]);                
            } else {
                // REPORT type
                add_timestamps_report(_agents[storage_idx], rx_time, msg.sender, msg.agents[i_agent]);
            }
        } else {
            // this block is for someone else
            // (but might contain a secondary range measurement)
            if (msg.agents[i_agent].last_range != 0){
                ekf_range_measurement_t new_range = {.id_A = (uint16_t) msg.header_s.sourceAddress,
                                                   .id_B = msg.agents[i_agent].id,
                                                   .range = msg.agents[i_agent].last_range/1000.0f,
                                                   .timestamp = time};
                _secondary_range_buffer.push_back(new_range);
            }
        }
    }
}
// Keep, updates _agents vecotor and tables
void SwarmRanging::calculate_direct_ranges(const float time)
{
    for (uint16_t i_agent=0; i_agent<_agents.size(); i_agent++){
        if(_agents[i_agent].tx_time[POLL].full == 0 ||
             _agents[i_agent].rx_time[POLL].full == 0 ||
             _agents[i_agent].tx_time[RESPONSE].full == 0 ||
             _agents[i_agent].rx_time[RESPONSE].full == 0 ||
             _agents[i_agent].tx_time[FINAL].full == 0 ||
             _agents[i_agent].rx_time[FINAL].full == 0 ||
             _agents[i_agent].rx_time[REPORT].full == 0){
            continue;
        } else if ((_agents[i_agent].rx_time[REPORT].full - _agents[i_agent].tx_time[POLL].full) > (1000 * RANGING_MAX_PERIOD)){
            // ranging took too long, only shift timestamps and wait for next message
            shift_timestamps(_agents[i_agent]);
        }else {
            uint8_t id = _agents[i_agent].id;
            main_mutex.lock_shared();
            float range = sqrt(pow(agents[_self_id]->state[STATE_X] - agents[id]->state[STATE_X], 2)
                                        + pow(agents[_self_id]->state[STATE_Y] - agents[id]->state[STATE_Y], 2));
            main_mutex.unlock_shared();

            // limit noise to 6 sigma (e.g. if there's an outlier filter)
            float noise = _rg.gaussian_float(0,MEAS_NOISE_UWB);
            noise = std::max(-6*MEAS_NOISE_UWB, std::min(6*MEAS_NOISE_UWB, noise));
            range += noise;
            _agents[i_agent].last_range_mm = (uint16_t) (range*1000);
            _agents[i_agent].t_last_range = time;

            ekf_range_measurement_t meas = {.id_A = _self_id,
                                        .id_B = _agents[i_agent].id,
                                        .range = range,
                                        .timestamp = time};
            _direct_range_buffer.push_back(meas);
            shift_timestamps(_agents[i_agent]);
        }
    }    
}
// Keep
void SwarmRanging::enqueue_srp(const swarm_ranging_ping_t* srp, const float rssi, bool in_range){
    if((uint16_t)srp->header_s.sourceAddress == _self_id){
        // failsafe to make sure we don't process our own pings
        return;
    }
    _srp_buffer_mutex.lock();
    if(in_range){
        _srp_buffer.push_back(*srp);
        _rssi_buffer.push_back(rssi);
    } else {
        _srp_buffer_not_in_range.push_back(*srp);
    }
    _srp_buffer_mutex.unlock();
}
// Unsure, uses _agents
void SwarmRanging::rel_loc_animation(const uint16_t ID){
    draw d;
    uint16_t idA, idB;
    float dx_g, dy_g, dx_l, dy_l;
    float dxA, dyA, dxB, dyB;
    float own_yaw = agents[ID]->state[STATE_YAW];

    // draw pings
    bool has_ping, has_range;
    for (uint16_t i_agent=0; i_agent<_agents.size(); i_agent++){
        has_ping = (_agents[i_agent].t_last_seen>simtime_seconds-ANIMATION_TIMEOUT);
        has_range = (_agents[i_agent].t_last_range>simtime_seconds-ANIMATION_TIMEOUT);

        if(has_ping && !(has_range)){
            idB = _agents[i_agent].id;
            dx_g = agents[idB]->state[STATE_X] - agents[ID]->state[STATE_X];
            dy_g = agents[idB]->state[STATE_Y] - agents[ID]->state[STATE_Y];
            rotate_g2l_xy(dx_g, dy_g, own_yaw, dx_l, dy_l);
            // d.segment(0.0f, 0.0f,dx_l, dy_l, orange);
            d.segment(0.0f, 0.0f,dx_g, dy_g, orange);
        }
    }

    // draw ranging
    for (int i_meas=_animation_buffer.size()-1; i_meas>=0; i_meas--){
        if (_animation_buffer[i_meas].timestamp>simtime_seconds-ANIMATION_TIMEOUT){
            idA = _animation_buffer[i_meas].id_A;
            idB = _animation_buffer[i_meas].id_B;

            dxA = agents[idA]->state[STATE_X] - agents[ID]->state[STATE_X];
            dyA = agents[idA]->state[STATE_Y] - agents[ID]->state[STATE_Y];

            dxB = agents[idB]->state[STATE_X] - agents[ID]->state[STATE_X];
            dyB = agents[idB]->state[STATE_Y] - agents[ID]->state[STATE_Y];
            
            d.segment(dxA, dyA, dxB, dyB, green);
        } else {
            // measurement is old
            _animation_buffer.erase(_animation_buffer.begin()+i_meas);
        }
    }
}

RangingEvaluator::RangingEvaluator()
{
    _airtime_accum_ns = 0;
    _total_airtime_ns = 0;

    _time_elapsed = 0;
    _last_load_calculation = 0;
    
    _current_load = 0;
    _avg_load = 0;
}
// Keep, but will have to be adapted, and more funcions added
void RangingEvaluator::add_message_by_payload(uint16_t payload_bits){
    uint64_t airtime = (UWB_PHY_HEADER_TIME_ns + (uint64_t)(1e9*payload_bits/UWB_DATARATE_bps));
    _airtime_accum_ns += airtime;
    _total_airtime_ns += airtime;
}

void RangingEvaluator::calculate_load(const float time)
{
    if (_last_load_calculation < time - RANGING_EVALUATION_DT){
        float dt = (time - _last_load_calculation);
        _time_elapsed += dt;

        _current_load = (float)(1e-9 * _airtime_accum_ns) / dt;
        _avg_load = (float)(1e-9 * _total_airtime_ns) / _time_elapsed;

        _airtime_accum_ns = 0;
        _last_load_calculation = time;
    }
}