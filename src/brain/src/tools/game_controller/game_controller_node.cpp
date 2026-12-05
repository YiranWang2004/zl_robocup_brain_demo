#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>

#include "game_controller_node.h"

GameControllerNode::GameControllerNode(string name) : rclcpp::Node(name)
{
    _socket = -1;

    declare_parameter<int>("port", 3838);
    declare_parameter<bool>("enable_ip_white_list", false);
    declare_parameter<vector<string>>("ip_white_list", vector<string>{});

    get_parameter("port", _port);
    RCLCPP_INFO(get_logger(), "[get_parameter] port: %d", _port);
    get_parameter("enable_ip_white_list", _enable_ip_white_list);
    RCLCPP_INFO(get_logger(), "[get_parameter] enable_ip_white_list: %d", _enable_ip_white_list);
    get_parameter("ip_white_list", _ip_white_list);
    RCLCPP_INFO(get_logger(), "[get_parameter] ip_white_list(len=%ld)", _ip_white_list.size());
    for (size_t i = 0; i < _ip_white_list.size(); i++)
    {
        RCLCPP_INFO(get_logger(), "[get_parameter]     --[%ld]: %s", i, _ip_white_list[i].c_str());
    }

    _publisher = create_publisher<game_controller_interface::msg::GameControlData>("/soccer/game_controller", 10);
}

GameControllerNode::~GameControllerNode()
{
    _running = false;
    if (_thread.joinable()) _thread.join(); // SO_RCVTIMEO保证退出不会卡在recvfrom。
    if (_socket >= 0) close(_socket);
}


void GameControllerNode::init()
{
    _socket = socket(AF_INET, SOCK_DGRAM, 0);
    if (_socket < 0)
    {
        RCLCPP_ERROR(get_logger(), "socket failed: %s", strerror(errno));
        throw runtime_error(strerror(errno));
    }

    timeval timeout{0, 200000};
    if (setsockopt(_socket, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) < 0)
        throw runtime_error("设置裁判接收超时失败");
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(_port);

    if (bind(_socket, (sockaddr *)&addr, sizeof(addr)) < 0)
    {
        RCLCPP_ERROR(get_logger(), "bind failed: %s (port=%d)", strerror(errno), _port);
        throw runtime_error(strerror(errno));
    }

    RCLCPP_INFO(get_logger(), "Listening for UDP broadcast on 0.0.0.0:%d", _port);
    RCLCPP_INFO(get_logger(), "支持HL v12=%zu字节、HSL v20=%zu字节", sizeof(HlRoboCupGameControlData), gc_protocol::v20_size);

    _thread = thread(&GameControllerNode::spin, this);
}

void GameControllerNode::spin()
{
    sockaddr_in remote_addr{};
    // 接收缓冲区大于所有受支持报文；MSG_TRUNC返回原始长度，不能误收截断大包。
    std::array<uint8_t, 2048> buffer{};
    while (_running && rclcpp::ok())
    {
        socklen_t remote_addr_len = sizeof(remote_addr);
        ssize_t ret = recvfrom(_socket, buffer.data(), buffer.size(), MSG_TRUNC,
                               (sockaddr *)&remote_addr, &remote_addr_len);
        if (ret < 0)
        {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue;
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "receiving UDP message failed: %s", strerror(errno));
            continue;
        }

        string remote_ip = inet_ntoa(remote_addr.sin_addr);

        if (!check_ip_white_list(remote_ip))
        {
            RCLCPP_INFO(get_logger(), "received packet from %s, but not in ip white list, ignore it", remote_ip.c_str());
            continue;
        }

        gc_protocol::Packet packet;
        std::string error;
        if (!gc_protocol::decode(buffer.data(), static_cast<size_t>(ret), packet, error)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "拒绝裁判包 ip=%s bytes=%ld: %s", remote_ip.c_str(), ret, error.c_str());
            continue;
        }
        game_controller_interface::msg::GameControlData msg;
        auto& data = packet.legacy;
        handle_packet(data, msg);
        msg.source_ip = remote_ip;
        msg.stopped = packet.stopped;
        msg.game_phase = packet.game_phase;
        msg.set_play = packet.set_play;
        msg.signed_secs_remaining = packet.secs_remaining;
        msg.signed_secondary_time = packet.secondary_time;
        for (size_t t = 0; t < 2; ++t) {
            msg.teams[t].message_budget = packet.budgets[t];
            msg.teams[t].goalkeeper_colour = packet.goalkeeper_colours[t];
        }
        _publisher->publish(msg);

        RCLCPP_INFO(get_logger(), "handle packet successfully ip=%s version=%u packet=%u state=%u stopped=%d phase=%u set_play=%u", remote_ip.c_str(), data.version, data.packetNumber, data.state, msg.stopped, msg.game_phase, msg.set_play);
    }
}


bool GameControllerNode::check_ip_white_list(string ip)
{
    if (!_enable_ip_white_list)
    {
        return true;
    }
    for (size_t i = 0; i < _ip_white_list.size(); i++)
    {
        if (ip == _ip_white_list[i])
        {
            return true;
        }
    }
    return false;
}

void GameControllerNode::handle_packet(HlRoboCupGameControlData &data, game_controller_interface::msg::GameControlData &msg)
{

    // header is fixed length 4
    for (int i = 0; i < 4; i++)
    {
        msg.header[i] = data.header[i];
    }
    msg.version = data.version;
    msg.packet_number = data.packetNumber;
    msg.players_per_team = data.playersPerTeam;
    msg.game_type = data.gameType;
    msg.state = data.state;
    msg.first_half = data.firstHalf;
    msg.kick_off_team = data.kickOffTeam;
    msg.secondary_state = data.secondaryState;
    // secondary_state_info is fixed length 4
    for (int i = 0; i < 4; i++)
    {
        msg.secondary_state_info[i] = data.secondaryStateInfo[i];
    }
    msg.drop_in_team = data.dropInTeam;
    msg.drop_in_time = data.dropInTime;
    msg.secs_remaining = data.secsRemaining;
    msg.secondary_time = data.secondaryTime;

    // teams is fixed length 2
    for (int i = 0; i < 2; i++)
    {
        msg.teams[i].team_number = data.teams[i].teamNumber;
        msg.teams[i].field_player_colour = data.teams[i].fieldPlayerColour;
        msg.teams[i].score = data.teams[i].score;
        msg.teams[i].penalty_shot = data.teams[i].penaltyShot;
        msg.teams[i].single_shots = data.teams[i].singleShots;
        msg.teams[i].coach_sequence = data.teams[i].coachSequence;

        int coach_message_len = sizeof(data.teams[i].coachMessage) / sizeof(data.teams[i].coachMessage[0]);
        msg.teams[i].coach_message.clear(); // because msg is reused, remember to clear it
        for (int j = 0; j < coach_message_len; j++)
        {
            msg.teams[i].coach_message.push_back(data.teams[i].coachMessage[j]);
        }

        // msg.teams[i].cocah
        msg.teams[i].coach.penalty = data.teams[i].coach.penalty;
        msg.teams[i].coach.secs_till_unpenalised = data.teams[i].coach.secsTillUnpenalised;
        msg.teams[i].coach.number_of_warnings = data.teams[i].coach.numberOfWarnings;
        msg.teams[i].coach.yellow_card_count = data.teams[i].coach.yellowCardCount;
        msg.teams[i].coach.red_card_count = data.teams[i].coach.redCardCount;
        msg.teams[i].coach.goal_keeper = data.teams[i].coach.goalKeeper;

        // msg.teams[i].coach_message is defined as a variable-length array, note the difference from fixed-length arrays
        int players_len = sizeof(data.teams[i].players) / sizeof(data.teams[i].players[0]);
        msg.teams[i].players.clear(); // because msg is reused, remember to clear it
        for (int j = 0; j < players_len; j++)
        {
            game_controller_interface::msg::RobotInfo rf;
            rf.penalty = data.teams[i].players[j].penalty;
            rf.secs_till_unpenalised = data.teams[i].players[j].secsTillUnpenalised;
            rf.number_of_warnings = data.teams[i].players[j].numberOfWarnings;
            rf.yellow_card_count = data.teams[i].players[j].yellowCardCount;
            rf.red_card_count = data.teams[i].players[j].redCardCount;
            rf.goal_keeper = data.teams[i].players[j].goalKeeper;
            msg.teams[i].players.push_back(rf);
        }
    }
}