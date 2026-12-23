/* SPDX-License-Identifier: GPL-2.0-only */
/* Single-link cfg80211 adapters for the Rephone WLAN driver. */

static bool mtk73_key_supported(struct wireless_dev *wdev, int link_id,
				enum nl80211_key_type type)
{
	return wdev && wdev->netdev && link_id <= 0 &&
	       (type == NL80211_KEYTYPE_GROUP || type == NL80211_KEYTYPE_PAIRWISE);
}

static int mtk73_add_key(struct wiphy *wiphy, struct wireless_dev *wdev,
			 int link_id, u8 index, enum nl80211_key_type type,
			 const u8 *mac, struct key_params *params)
{
	if (!mtk73_key_supported(wdev, link_id, type))
		return -EOPNOTSUPP;

	return mtk_cfg_add_key(wiphy, wdev->netdev, link_id, index,
			       type == NL80211_KEYTYPE_PAIRWISE, mac, params);
}

static int mtk73_get_key(struct wiphy *wiphy, struct wireless_dev *wdev,
			 int link_id, u8 index, enum nl80211_key_type type,
			 const u8 *mac, void *cookie,
			 void (*callback)(void *, struct key_params *))
{
	if (!mtk73_key_supported(wdev, link_id, type))
		return -EOPNOTSUPP;

	return mtk_cfg_get_key(wiphy, wdev->netdev, link_id, index,
			       type == NL80211_KEYTYPE_PAIRWISE, mac, cookie, callback);
}

static int mtk73_del_key(struct wiphy *wiphy, struct wireless_dev *wdev,
			 int link_id, u8 index, enum nl80211_key_type type, const u8 *mac)
{
	if (!mtk73_key_supported(wdev, link_id, type))
		return -EOPNOTSUPP;

	return mtk_cfg_del_key(wiphy, wdev->netdev, link_id, index,
			       type == NL80211_KEYTYPE_PAIRWISE, mac);
}

static int mtk73_set_default_mgmt_key(struct wiphy *wiphy, struct wireless_dev *wdev,
				      int link_id, u8 index)
{
	if (!wdev || !wdev->netdev || link_id > 0)
		return -EOPNOTSUPP;

	return mtk_cfg_set_default_mgmt_key(wiphy, wdev->netdev, link_id, index);
}

static int mtk73_get_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			     const u8 *mac, struct station_info *info)
{
	if (!wdev || !wdev->netdev)
		return -EOPNOTSUPP;

	return mtk_cfg_get_station(wiphy, wdev->netdev, mac, info);
}

#if CFG_SUPPORT_TDLS
static int mtk73_change_station(struct wiphy *wiphy, struct wireless_dev *wdev,
				const u8 *mac, struct station_parameters *params)
{
	if (!wdev || !wdev->netdev)
		return -EOPNOTSUPP;

	return mtk_cfg_change_station(wiphy, wdev->netdev, mac, params);
}

static int mtk73_add_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			     const u8 *mac, struct station_parameters *params)
{
	if (!wdev || !wdev->netdev)
		return -EOPNOTSUPP;

	return mtk_cfg_add_station(wiphy, wdev->netdev, mac, params);
}
#endif

static int mtk73_remain_on_channel(struct wiphy *wiphy, struct wireless_dev *wdev,
				   struct ieee80211_channel *channel, unsigned int duration,
				   u64 cookie, const u8 *rx_addr)
{
	if (rx_addr)
		return -EOPNOTSUPP;

	return mtk_cfg_remain_on_channel(wiphy, wdev, channel, duration, &cookie);
}

static int mtk73_mgmt_tx(struct wiphy *wiphy, struct wireless_dev *wdev,
			 struct cfg80211_mgmt_tx_params *params, u64 cookie)
{
	return mtk_cfg_mgmt_tx(wiphy, wdev, params, &cookie);
}

#if CFG_SUPPORT_DFS_MASTER == 1
static int mtk73_start_radar_detection(struct wiphy *wiphy, struct net_device *dev,
				       struct cfg80211_chan_def *chandef, u32 cac_ms,
				       int link_id)
{
	if (link_id > 0)
		return -EOPNOTSUPP;

	return mtk_cfg_start_radar_detection(wiphy, dev, chandef, cac_ms);
}
#endif

#if CFG_ENABLE_WIFI_DIRECT_CFG_80211
static int mtk73_change_beacon(struct wiphy *wiphy, struct net_device *dev,
			       struct cfg80211_ap_update *params)
{
	if (params->fils_discovery.update ||
	    params->unsol_bcast_probe_resp.update ||
	    params->s1g_short_beacon.update || params->he_obss_pd.enable)
		return -EOPNOTSUPP;

	return mtk_cfg_change_beacon(wiphy, dev, &params->beacon);
}

static int mtk73_set_wiphy_params(struct wiphy *wiphy, int radio, u32 changed)
{
	if (radio > 0)
		return -EOPNOTSUPP;

	return mtk_cfg_set_wiphy_params(wiphy, changed);
}

static int mtk73_set_txpower(struct wiphy *wiphy, struct wireless_dev *wdev,
			     int radio, enum nl80211_tx_power_setting type, int mbm)
{
	if (radio > 0)
		return -EOPNOTSUPP;

	return mtk_cfg_set_txpower(wiphy, wdev, type, mbm);
}

static int mtk73_get_txpower(struct wiphy *wiphy, struct wireless_dev *wdev,
			     int radio, unsigned int link_id, int *dbm)
{
	if (radio > 0 || link_id)
		return -EOPNOTSUPP;

	return mtk_cfg_get_txpower(wiphy, wdev, dbm);
}
#endif

static int mtk73_del_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			     struct station_del_parameters *params)
{
	if (!wdev || !wdev->netdev)
		return -EOPNOTSUPP;

	return mtk_cfg_del_station(wiphy, wdev->netdev, params);
}
